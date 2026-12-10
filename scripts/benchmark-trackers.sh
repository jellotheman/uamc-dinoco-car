#!/bin/bash
# Run one arm of the tracker benchmark (a tracker and an odometry setting) through test-sim.sh,
# keep every run's directory, and turn each recording into metrics JSON and a comparison table.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/benchmark-trackers.sh --out DIR --tracker lane_steering|rpp [--odom-error none|car_like]
         [--bypass-tracker lane_steering|rpp] [--mode quick|basic|qual|all] [--repeat N] [--tag NAME] [--install-base DIR | --incremental [DIR]]
         [--domain ID]
       ./scripts/benchmark-trackers.sh --out DIR --compare

Runs `test-sim.sh MODE --tracker T --odom-error E` N times (default 1), one after another, each
into DIR/T-E/TAG-k (TAG defaults to MODE). With --bypass-tracker B the Basic bypass tracker is
selected too (--bypass-tracker B on test-sim.sh) and the arm directory is DIR/T-E-bypass-B. Each case directory then holds benchmark.json (the
tracker_benchmark metrics) beside score.json. The test-sim.sh output is kept as test-sim.log.
A run directory whose name ends in -failed is kept but left out of the table. After the repeats,
DIR/comparison.md is rewritten from every benchmark.json under DIR. Run arms one after another,
never in parallel: each one drives a live simulation.

  --compare   Only rebuild DIR/comparison.md (needs a sourced install with uamc_bringup).
EOF
}

out=''
tracker=''
odom_error='none'
bypass_tracker=''
mode='quick'
repeat=1
tag=''
install_base=''
incremental=0
incremental_dir=''
domain=''
compare_only=0

while (( $# > 0 )); do
  case "$1" in
    --out) out=$2; shift 2 ;;
    --tracker) tracker=$2; shift 2 ;;
    --odom-error) odom_error=$2; shift 2 ;;
    --bypass-tracker) bypass_tracker=$2; shift 2 ;;
    --mode) mode=$2; shift 2 ;;
    --repeat) repeat=$2; shift 2 ;;
    --tag) tag=$2; shift 2 ;;
    --install-base) install_base=$2; shift 2 ;;
    --domain) domain=$2; shift 2 ;;
    --compare) compare_only=1; shift ;;
    --incremental)
      incremental=1
      shift
      if (( $# > 0 )) && [[ "$1" != -* ]]; then incremental_dir=$1; shift; fi
      ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n "$out" ]] || { echo '--out is required.' >&2; usage >&2; exit 2; }
if (( ! compare_only )); then
  case "$tracker" in lane_steering|rpp) ;; *) echo '--tracker lane_steering or rpp is required.' >&2; exit 2 ;; esac
  case "$bypass_tracker" in ''|lane_steering|rpp) ;; *) echo '--bypass-tracker must be lane_steering or rpp.' >&2; exit 2 ;; esac
  case "$odom_error" in none|car_like) ;; *) echo '--odom-error must be none or car_like.' >&2; exit 2 ;; esac
  case "$mode" in quick|basic|qual|all) ;; *) echo '--mode must be quick, basic, qual or all.' >&2; exit 2 ;; esac
  [[ "$repeat" =~ ^[1-9][0-9]*$ ]] || { echo '--repeat must be a positive integer.' >&2; exit 2; }
  if (( incremental )) && [[ -n "$install_base" ]]; then
    echo 'Use either --install-base or --incremental, not both.' >&2
    exit 2
  fi
fi

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
mkdir -p "$out"
out=$(CDPATH='' cd -- "$out" && pwd)
tag=${tag:-$mode}

if (( incremental )); then
  # shellcheck source=lib/incremental.sh
  source "$repo_root/scripts/lib/incremental.sh"
  incremental_dir=${incremental_dir:-$(uamc_default_incremental_dir "$repo_root/ros2_ws")}
  echo "==> Updating incremental workspace $incremental_dir"
  "$repo_root/scripts/test-ros.sh" --incremental "$incremental_dir" --build-only
  install_base="$incremental_dir/install"
fi

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_STATIC_PEERS GZ_PARTITION
set +u
source /opt/ros/jazzy/setup.bash
if [[ -n "$install_base" ]]; then
  # shellcheck disable=SC1091
  source "$install_base/local_setup.bash"
fi
set -u
benchmark="$(ros2 pkg prefix uamc_bringup)/lib/uamc_bringup/tracker_benchmark"

record_metrics() {
  local session_json case_dir record_dir
  while IFS= read -r session_json; do
    record_dir=$(dirname -- "$session_json")
    case_dir=$(dirname -- "$record_dir")
    if ! "$benchmark" run "$record_dir" -o "$case_dir/benchmark.json"; then
      echo "tracker_benchmark failed for $record_dir" >&2
    fi
  done < <(find "$1" -mindepth 4 -maxdepth 4 -name session.json | sort)
}

write_comparison() {
  local -a files=()
  while IFS= read -r file; do files+=("$file"); done \
    < <(find "$out" -name benchmark.json -not -path '*-failed/*' | sort)
  if (( ${#files[@]} > 0 )); then
    "$benchmark" compare "${files[@]}" -o "$out/comparison.md"
    echo "==> Comparison table: $out/comparison.md (${#files[@]} runs)"
  fi
}

if (( ! compare_only )); then
  arm_dir="$out/$tracker-$odom_error"
  declare -a sim_args=("$mode" --tracker "$tracker" --odom-error "$odom_error")
  if [[ -n "$bypass_tracker" ]]; then
    arm_dir="$arm_dir-bypass-$bypass_tracker"
    sim_args+=(--bypass-tracker "$bypass_tracker")
  fi
  [[ -n "$install_base" ]] && sim_args+=(--install-base "$install_base")
  [[ -n "$domain" ]] && sim_args+=(--domain "$domain")
  status=0
  for (( k = 1; k <= repeat; k++ )); do
    run_dir="$arm_dir/$tag-$k"
    mkdir -p "$run_dir"
    echo "==> $tracker / $odom_error / ${bypass_tracker:+bypass $bypass_tracker / }$mode, repeat $k of $repeat -> $run_dir"
    rc=0
    "$repo_root/scripts/test-sim.sh" "${sim_args[@]}" --evidence-dir "$run_dir" \
      2>&1 | tee "$run_dir/test-sim.log" || rc=$?
    if (( rc != 0 )); then
      status=1
    fi
    record_metrics "$run_dir"
  done
  write_comparison
  exit "$status"
fi

write_comparison
