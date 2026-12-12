#!/bin/bash
# Detector dataset and offline evaluation (Increment 3, T8c): generate the sim dataset, check it, and
# score a detector (or the truth boxes) on it. Sim only; one Gazebo for `generate`.
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage:
  ./scripts/dataset.sh generate OUT_DIR [--sessions N] [--frames-per-session N] [--seed N]
                       [--grounds default,asphalt,slate] [--skies none|all|ID,...]
                       [--domain ID] [INSTALL]
  ./scripts/dataset.sh check DATASET_DIR [INSTALL]
  ./scripts/dataset.sh evaluate DATASET_DIR --mode oracle|model [--split holdout|val|train|all]
                       [--detector-params FILE] [--observation-params FILE] [--alias model_name=our_name,...] [--iou 0.5]
                       [--limit N] [--out DIR] [--title TEXT] [--note TEXT]... [INSTALL]

INSTALL is --install-base DIR or --incremental [DIR] (the same persistent workspace as
test-ros.sh --incremental); one of them is required.

generate   Starts the Intermediate course scene (one Gazebo, ROS domain --domain, default 120,
           never 97) and writes randomised, labelled frames to OUT_DIR. Whole sessions go to
           train, val or hold-out (at least 3 sessions). Not for committing: OUT_DIR is large.
           --grounds / --skies vary the ground texture and the sky picture per session (CC0 assets
           fetched once into ~/.cache/uamc; the simulator restarts when they change).
check      The dataset check the Colab notebook runs first (no GPU, no simulator).
evaluate   Runs the detector over a split with evaluate_detector and writes OUT/results.tsv and
           OUT/table.md (per class and distance band: recall, precision, range error, light state).
           --mode oracle uses the labelled boxes as the detections (range and light state alone).
           --mode model reads the model from --detector-params, the same file object_detector uses
           (it needs a build with NCNN: UAMC_NCNN_PREFIX). --alias maps a model's class names onto the
           dataset's, e.g. "stop sign=stop" for the COCO smoke model. --observation-params FILE
           (default: the installed observation.yaml) gives the range and light-state steps the
           observation node's own values.
USAGE
}

(( $# >= 1 )) || { usage >&2; exit 2; }
command=$1
shift
case "$command" in
  generate|check|evaluate) ;;
  -h|--help) usage; exit 0 ;;
  *) usage >&2; exit 2 ;;
esac

target=''
sessions=''
frames=''
seed=''
grounds=''
skies=''
domain=120
mode=''
split=holdout
params=''
observation_params=''
alias_map=''
iou=''
limit=''
out=''
title=''
notes=()
install_base=''
incremental=0
incremental_dir=''
while (( $# > 0 )); do
  case "$1" in
    --sessions) sessions=$2; shift 2 ;;
    --frames-per-session) frames=$2; shift 2 ;;
    --seed) seed=$2; shift 2 ;;
    --grounds) grounds=$2; shift 2 ;;
    --skies) skies=$2; shift 2 ;;
    --domain) domain=$2; shift 2 ;;
    --mode) mode=$2; shift 2 ;;
    --split) split=$2; shift 2 ;;
    --detector-params) params=$2; shift 2 ;;
    --observation-params) observation_params=$2; shift 2 ;;
    --alias) alias_map=$2; shift 2 ;;
    --iou) iou=$2; shift 2 ;;
    --limit) limit=$2; shift 2 ;;
    --out) out=$2; shift 2 ;;
    --title) title=$2; shift 2 ;;
    --note) notes+=("$2"); shift 2 ;;
    --install-base) install_base=$2; shift 2 ;;
    --incremental)
      incremental=1
      if (( $# > 1 )) && [[ "$2" != -* ]]; then incremental_dir=$2; shift; fi
      shift ;;
    -h|--help) usage; exit 0 ;;
    -*) echo "Unknown option $1" >&2; usage >&2; exit 2 ;;
    *) if [[ -z "$target" ]]; then target=$1; shift; else echo "Unexpected argument $1" >&2; exit 2; fi ;;
  esac
done
[[ -n "$target" ]] || { echo "Give the $command directory." >&2; exit 2; }
if [[ "$domain" == 97 || ! "$domain" =~ ^(0|[1-9][0-9]*)$ ]] || (( domain > 232 )); then
  echo "ROS domain must be 0-232 and never 97 (replay only); got '$domain'." >&2
  exit 2
fi

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=lib/render.sh
source "$repo_root/scripts/lib/render.sh"
uamc_render_setup
if (( incremental )); then
  [[ -z "$install_base" ]] || { echo 'Use either --install-base or --incremental.' >&2; exit 2; }
  if [[ -z "$incremental_dir" ]]; then
    # shellcheck source=lib/incremental.sh
    source "$repo_root/scripts/lib/incremental.sh"
    incremental_dir=$(uamc_default_incremental_dir "$repo_root/ros2_ws")
  fi
  "$repo_root/scripts/test-ros.sh" --incremental "$incremental_dir" --build-only
  install_base="$incremental_dir/install"
fi
[[ -n "$install_base" ]] || { echo 'Give --install-base DIR or --incremental.' >&2; exit 2; }

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_STATIC_PEERS GZ_PARTITION
set +u
source /opt/ros/jazzy/setup.bash
source "$(CDPATH='' cd -- "$install_base" && pwd)/local_setup.bash"
set -u
export ROS_DOMAIN_ID="$domain" ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

case "$command" in
  generate)
    args=("$target")
    [[ -n "$sessions" ]] && args+=(--sessions "$sessions")
    [[ -n "$frames" ]] && args+=(--frames-per-session "$frames")
    [[ -n "$seed" ]] && args+=(--seed "$seed")
    [[ -n "$grounds" ]] && args+=(--grounds "$grounds")
    [[ -n "$skies" ]] && args+=(--skies "$skies")
    exec ros2 run uamc_sim generate_dataset "${args[@]}"
    ;;
  check)
    exec python3 -c 'import json, sys
from uamc_sim.dataset_check import check_dataset
print(json.dumps(check_dataset(sys.argv[1]), indent=1))' "$target"
    ;;
  evaluate)
    [[ "$mode" == oracle || "$mode" == model ]] || { echo '--mode oracle|model is required.' >&2; exit 2; }
    out=${out:-$target/eval-$mode-$split}
    mkdir -p "$out"
    tool="$(ros2 pkg prefix uamc_perception)/lib/uamc_perception/evaluate_detector"
    args=(--dataset "$target" --split "$split" --mode "$mode" --out "$out/results.tsv")
    # The range and light-state steps run with the observation node's own values (default: the
    # installed config/observation.yaml), so the table judges what the node runs.
    observation_params=${observation_params:-$(ros2 pkg prefix uamc_perception)/share/uamc_perception/config/observation.yaml}
    mapfile -t observation_args < <(python3 -m uamc_sim.eval_args --observation "$observation_params")
    args+=("${observation_args[@]}")
    [[ -n "$iou" ]] && args+=(--iou "$iou")
    [[ -n "$limit" ]] && args+=(--limit "$limit")
    [[ -n "$alias_map" ]] && args+=(--alias "$alias_map")
    if [[ "$mode" == model ]]; then
      [[ -n "$params" ]] || { echo '--mode model needs --detector-params FILE.' >&2; exit 2; }
      default_classes="$(ros2 pkg prefix uamc_perception)/share/uamc_perception/config/uamc_classes.txt"
      mapfile -t model_args < <(python3 -m uamc_sim.eval_args "$params" "$default_classes")
      args+=("${model_args[@]}")
    fi
    "$tool" "${args[@]}"
    note_args=()
    [[ "$mode" == oracle ]] && note_args+=(--oracle)
    for n in ${notes[@]+"${notes[@]}"}; do note_args+=(--note "$n"); done
    python3 -m uamc_sim.accuracy_table "$out/results.tsv" --title "${title:-Offline accuracy: $mode on $split}" \
      ${note_args[@]+"${note_args[@]}"} > "$out/table.md"
    echo "==> $out/table.md"
    ;;
esac
