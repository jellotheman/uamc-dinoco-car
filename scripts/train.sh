#!/bin/bash
# Detector training from the command line (Increment 3, T8e): upload a generated dataset to Kaggle,
# train YOLOX-nano on a free GPU there, bring the NCNN files back, and score them offline.
# The Colab notebook is the manual route; this is the same recipe (uamc_sim/detector_recipe.py).
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage:
  ./scripts/train.sh DATASET_DIR [--smoke | --epochs N] [--batch-size N] [--models-dir DIR]
                     [--retrain] [--dry-run] [--no-evaluate] [INSTALL]
  ./scripts/train.sh export-check [DATASET_DIR] [--work-dir DIR] [INSTALL]

DATASET_DIR is a directory made by ./scripts/dataset.sh generate.

train      Zips the dataset, uploads it as a PRIVATE Kaggle dataset, pushes a PRIVATE GPU script
           kernel (YOLOX-nano, Apache-2.0), polls it (sleep loop, 90 s), downloads the output,
           unpacks model.param, model.bin, uamc_classes.txt and detector_params.yaml into
           --models-dir (default ~/.local/share/uamc/models/uamc_yolox_nano) and, when INSTALL is
           given, runs the offline evaluation on the hold-out and writes the accuracy table
           (MODELS_DIR/eval-holdout/table.md). Run it again after an interruption: it re-attaches to
           the running kernel; with unchanged inputs it only downloads. --smoke trains 2 epochs to
           try the whole path. --dry-run prints the plan and checks the credential only.
export-check
           No Kaggle, no GPU: builds an UNTRAINED YOLOX-nano on this PC's CPU and runs the recipe's
           install, ONNX, pnnx and Focus-patch steps; with INSTALL it also loads the result with the
           detector (detect_image) and checks the output layout. De-risks the export before spending
           GPU quota. With DATASET_DIR it also runs one training step on the CPU through YOLOX's own
           data loader (a layout or annotation mismatch shows up here). Needs about 3 GB of disk for a CPU PyTorch virtualenv (first run only).

INSTALL is --install-base DIR or --incremental [DIR] (as for dataset.sh); an NCNN build needs
UAMC_NCNN_PREFIX. Credential: a Kaggle API token in ~/.kaggle/access_token or $KAGGLE_API_TOKEN
(never read by this script); without one the command stops and lists the one-time steps.
USAGE
}

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
sim_pkg="$repo_root/ros2_ws/src/uamc_sim"
state_root=${UAMC_STATE_DIR:-$HOME/.local/share/uamc}
kaggle_venv=${UAMC_KAGGLE_VENV:-$state_root/kaggle-venv}
cpu_venv=${UAMC_EXPORT_CHECK_VENV:-$state_root/train-cpu-venv}
# Pinned: kaggle 2.2.5 imports six without declaring it, so six is pinned beside it.
kaggle_pins=(kaggle==2.2.5 six==1.17.0)
pip_pin=pip==25.3
torch_pins=(torch==2.15.0 torchvision==0.29.2)

(( $# >= 1 )) || { usage >&2; exit 2; }
verb=train
case "$1" in
  -h|--help) usage; exit 0 ;;
  export-check) verb=export-check; shift ;;
esac

dataset=''
py_args=()
no_evaluate=0
dry_run=0
work_dir=''
install_args=()
while (( $# > 0 )); do
  case "$1" in
    --install-base) install_args+=(--install-base "$2"); shift 2 ;;
    --incremental)
      install_args+=(--incremental)
      if (( $# > 1 )) && [[ "$2" != -* ]]; then install_args+=("$2"); shift; fi
      shift ;;
    --no-evaluate) no_evaluate=1; shift ;;
    --dry-run) dry_run=1; py_args+=("$1"); shift ;;
    --work-dir) work_dir=$2; py_args+=("$1" "$2"); shift 2 ;;
    --epochs|--batch-size|--models-dir|--username|--poll-seconds|--max-hours)
      py_args+=("$1" "$2"); shift 2 ;;
    --smoke|--retrain) py_args+=("$1"); shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown option $1" >&2; usage >&2; exit 2 ;;
    *) if [[ -z "$dataset" ]]; then dataset=$1; shift; else echo "Unexpected argument $1" >&2; exit 2; fi ;;
  esac
done

# A virtualenv without needing python3-venv's ensurepip (not installed on a stock WSL Ubuntu).
make_venv() {
  local venv=$1
  if python3 -m venv "$venv" 2>/dev/null && [[ -x "$venv/bin/pip" ]]; then return; fi
  rm -rf "$venv"
  python3 -m venv --without-pip "$venv"
  local bootstrap
  bootstrap=$(mktemp)
  curl -sSfL https://bootstrap.pypa.io/get-pip.py -o "$bootstrap"
  "$venv/bin/python" "$bootstrap" "$pip_pin" >/dev/null
  rm -f "$bootstrap"
}

ensure_venv() {  # venv stamp-text pip-args...
  local venv=$1 want=$2
  shift 2
  if [[ -x "$venv/bin/pip" && -f "$venv/.uamc-pins" && "$(cat "$venv/.uamc-pins")" == "$want" ]]; then return; fi
  echo "==> Setting up $venv ($want)"
  [[ -x "$venv/bin/pip" ]] || make_venv "$venv"
  "$venv/bin/pip" install -q --disable-pip-version-check "$@"
  printf '%s' "$want" > "$venv/.uamc-pins"
}

source_install() {
  local repo=$repo_root
  if [[ "${install_args[0]:-}" == --incremental ]]; then
    local dir=${install_args[1]:-}
    if [[ -z "$dir" ]]; then
      # shellcheck source=lib/incremental.sh
      source "$repo/scripts/lib/incremental.sh"
      dir=$(uamc_default_incremental_dir "$repo/ros2_ws")
    fi
    install_base="$dir/install"
  else
    install_base=${install_args[1]}
  fi
  [[ -f "$install_base/local_setup.bash" ]] || { echo "No build at $install_base: run dataset.sh or test-ros.sh --incremental first." >&2; exit 2; }
}

case "$verb" in
  train)
    [[ -n "$dataset" ]] || { echo 'Give the dataset directory (made by dataset.sh generate).' >&2; exit 2; }
    py_args=("$dataset" "${py_args[@]}")
    kaggle_cli=$kaggle_venv/bin/kaggle
    if (( ! dry_run )); then
      ensure_venv "$kaggle_venv" "${kaggle_pins[*]} $pip_pin" "${kaggle_pins[@]}"
    fi
    log=$(mktemp)
    trap 'rm -f "$log"' EXIT
    PYTHONPATH="$sim_pkg${PYTHONPATH:+:$PYTHONPATH}" python3 -m uamc_sim.kaggle_train "${py_args[@]}" --kaggle "$kaggle_cli" \
      | tee "$log"
    (( dry_run )) && exit 0
    params=$(sed -n 's/^DETECTOR_PARAMS=//p' "$log" | tail -1)
    [[ -n "$params" ]] || { echo 'No detector parameter file was reported.' >&2; exit 1; }
    if (( no_evaluate )) || (( ${#install_args[@]} == 0 )); then
      echo "==> Skipping the offline evaluation (needs INSTALL). To run it:"
      echo "    ./scripts/dataset.sh evaluate $dataset --mode model --split holdout --detector-params $params --incremental"
      exit 0
    fi
    "$repo_root/scripts/dataset.sh" evaluate "$dataset" --mode model --split holdout --detector-params "$params" \
      --out "$(dirname "$params")/eval-holdout" --title 'Offline accuracy: Kaggle-trained YOLOX-nano on the hold-out' \
      "${install_args[@]}"
    ;;
  export-check)
    ensure_venv "$cpu_venv" "${torch_pins[*]} $pip_pin" "${torch_pins[@]}" --index-url https://download.pytorch.org/whl/cpu
    work=${work_dir:-$state_root/training/export-check}
    out=$work/uamc_detector_ncnn
    rm -rf "$out"
    dataset_args=()
    [[ -z "$dataset" ]] || dataset_args=(--dataset "$dataset")
    PYTHONPATH="$sim_pkg" "$cpu_venv/bin/python" -m uamc_sim.export_check --work-dir "$work" --out-dir "$out" \
      ${dataset_args[@]+"${dataset_args[@]}"}
    if (( ${#install_args[@]} > 0 )); then
      source_install
      set +u
      source /opt/ros/jazzy/setup.bash
      source "$install_base/local_setup.bash"
      set -u
      tool="$(ros2 pkg prefix uamc_perception)/lib/uamc_perception/detect_image"
      [[ -x "$tool" ]] || { echo "detect_image missing: build with UAMC_NCNN_PREFIX set." >&2; exit 1; }
      classes=$out/uamc_classes.txt
      echo "==> Loading the untrained model with the car's detector (detect_image)"
      "$tool" --param "$out/model.param" --bin "$out/model.bin" --classes "$classes" \
        --input 416x320 --score 0.0 --repeat 3 "$work/blank.png"
    else
      echo "==> Skipped the load check with the car's detector (needs INSTALL)."
    fi
    ;;
esac
