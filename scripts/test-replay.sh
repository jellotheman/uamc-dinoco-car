#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-replay.sh [--record PATH | --course] [--marks white] [--camera-observations DETECTOR_PARAMS] [--expect N] [--install-base DIR] [--domain ID] [--evidence-dir DIR] [--help]

Run isolated read-only replay verification (domain 97) alongside a separate
disarmed live Gazebo graph (--live). If --record is omitted, first generates a
fresh closed Qualification nominal recording using practice_smoke.py.

Options:
  --record PATH        Closed recording directory containing session.json and bag/
  --course             Instead of the Qualification recording, generate a fresh course-session
                       recording (Intermediate course, Qualification operator stop, so
                       --expect 2) and replay it: the truth observer's topics, the route
                       truth, the matcher's route progress and the course view are checked
  --marks white        Instead of the Qualification recording, generate a fresh Basic
                       recording on the white-marked scene (basic nominal, outcome 1) and
                       replay it. The replay must carry the lane node's camera
                       /perception/landmarks events, or it fails
  --camera-observations PARAMS
                       With a generated recording: also run the detector (object_detector
                       parameter file PARAMS, which must name a model) and the camera
                       observation node (T8b) in the session, so the replay carries and checks
                       /perception/detections, /perception/objects, the camera's signs and
                       signals and (with --course) the truth observer's reference topics. It
                       fails if /perception/detections or /perception/signals is empty
                       (a model that finds nothing is not a check)
  --expect N           Recorded terminal outcome the replay must show with --record
                       (default 1, Qualification success; 2 for an operator stop; 0
                       for no terminal result)
  --install-base DIR   Prebuilt colcon install directory (default: clean temp build)
  --domain ID          Unused localhost ROS_DOMAIN_ID for --live graph, never 97
  --evidence-dir DIR   Directory to retain replay logs and check.json
  -h, --help           Show this help text and exit
EOF
}

record_dir=''
expect=1
course=false
camera_params=''
marks=''
install_base=''
domain=''
evidence_dir=''

while (( $# > 0 )); do
  case "$1" in
    --record)
      [[ $# -ge 2 ]] || { echo '--record requires a directory.' >&2; exit 2; }
      record_dir=$2
      shift 2
      ;;
    --course)
      course=true
      expect=2
      shift
      ;;
    --marks)
      [[ $# -ge 2 && "$2" == white ]] || { echo '--marks requires white (the colour Basic recording is the default smoke).' >&2; exit 2; }
      marks=$2
      expect=1
      shift 2
      ;;
    --camera-observations)
      [[ $# -ge 2 && -f "$2" ]] || { echo '--camera-observations requires an object_detector parameter file.' >&2; exit 2; }
      camera_params=$(realpath -- "$2")
      shift 2
      ;;
    --expect)
      [[ $# -ge 2 && "$2" =~ ^[0-3]$ ]] || { echo '--expect requires an outcome from 0 to 3.' >&2; exit 2; }
      expect=$2
      shift 2
      ;;
    --install-base)
      [[ $# -ge 2 ]] || { echo '--install-base requires a directory.' >&2; exit 2; }
      install_base=$2
      shift 2
      ;;
    --domain)
      [[ $# -ge 2 ]] || { echo '--domain requires a domain ID.' >&2; exit 2; }
      domain=$2
      shift 2
      ;;
    --evidence-dir)
      [[ $# -ge 2 ]] || { echo '--evidence-dir requires a directory.' >&2; exit 2; }
      evidence_dir=$2
      shift 2
      ;;
    -h|--help)
      usage
      exit 0
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=lib/render.sh
source "$repo_root/scripts/lib/render.sh"
uamc_render_setup

validate_domain() {
  local value=$1
  if [[ ! "$value" =~ ^(0|[1-9][0-9]*)$ ]] || (( value > 232 )); then
    echo "ROS_DOMAIN_ID must be a canonical decimal integer between 0 and 232 (got '$value')." >&2
    return 1
  fi
  if (( value == 97 )); then
    echo 'ROS_DOMAIN_ID 97 is reserved for isolated replay and cannot be used as the --live domain.' >&2
    return 1
  fi
}

pick_unused_domain() {
  python3 - <<'PY'
import fcntl
import os
from pathlib import Path
import sys

uid = os.getuid()
cache_dir = Path.home() / '.cache'
for candidate in list(range(108, 233)) + list(range(1, 97)) + list(range(98, 108)):
    if candidate == 97:
        continue
    locks = [
        cache_dir / f'uamc-practice-{candidate}.lock',
        Path(f'/tmp/uamc-practice-{uid}-{candidate}.lock'),
    ]
    busy = False
    for path in locks:
        if not path.exists():
            continue
        with path.open('a+') as handle:
            try:
                fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
            except BlockingIOError:
                busy = True
                break
            finally:
                try:
                    fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
                except OSError:
                    pass
    if not busy:
        print(candidate)
        sys.exit(0)
sys.exit(1)
PY
}

check_replay_domain_free() {
  python3 - <<'PY'
import fcntl
import os
from pathlib import Path
import sys

lock_path = Path(f'/tmp/uamc-replay-{os.getuid()}-97.lock')
if not lock_path.exists():
    sys.exit(0)
with lock_path.open('a+') as handle:
    try:
        fcntl.flock(handle.fileno(), fcntl.LOCK_EX | fcntl.LOCK_NB)
    except BlockingIOError:
        sys.stderr.write(f'Replay domain 97 is currently held by another process ({lock_path}).\n')
        sys.exit(1)
    finally:
        try:
            fcntl.flock(handle.fileno(), fcntl.LOCK_UN)
        except OSError:
            pass
PY
}

if [[ -n "$marks" && ( "$course" == true || -n "$camera_params" || -n "$record_dir" ) ]]; then
  echo '--marks white cannot be combined with --course, --camera-observations or --record.' >&2
  exit 2
fi

if [[ -n "$domain" ]]; then
  validate_domain "$domain"
else
  domain=$(pick_unused_domain) || {
    echo 'Could not find an unused live ROS_DOMAIN_ID.' >&2
    exit 1
  }
fi

check_replay_domain_free

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy is required at /opt/ros/jazzy.' >&2
  exit 1
fi

unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH ROS_STATIC_PEERS GZ_PARTITION

temp_ws=''
cleanup_ws() {
  if [[ -n "$temp_ws" && -d "$temp_ws" ]]; then
    rm -rf "$temp_ws"
  fi
}

set +u
source /opt/ros/jazzy/setup.bash
set -u

if [[ -n "$install_base" ]]; then
  install_base=$(CDPATH='' cd -- "$install_base" && pwd)
  if [[ -r "$install_base/local_setup.bash" ]]; then
    set +u
    source "$install_base/local_setup.bash"
    set -u
  elif [[ -r "$install_base/setup.bash" ]]; then
    set +u
    source "$install_base/setup.bash"
    set -u
  else
    echo "Invalid --install-base '$install_base': missing setup.bash/local_setup.bash." >&2
    exit 1
  fi
else
  temp_ws=$(mktemp -d "${TMPDIR:-/tmp}/uamc-replay-ws.XXXXXXXX")
  echo "==> Building clean ROS 2 workspace in $temp_ws"
  # shellcheck source=lib/build.sh
  source "$repo_root/scripts/lib/build.sh"
  uamc_build_setup
  if ! MAKEFLAGS=$UAMC_MAKEFLAGS colcon --log-base "$temp_ws/log" build \
      --base-paths "$repo_root/ros2_ws/src" \
      --build-base "$temp_ws/build" \
      --install-base "$temp_ws/install" \
      --executor sequential \
      --event-handlers console_direct+ \
      --cmake-args -DBUILD_TESTING=OFF "${uamc_cmake_cache_args[@]}"; then
    echo "Clean workspace build failed; build logs kept at $temp_ws" >&2
    exit 1
  fi
  trap cleanup_ws EXIT
  set +u
  source "$temp_ws/install/local_setup.bash"
  set -u
fi

if [[ -n "$evidence_dir" ]]; then
  mkdir -p "$evidence_dir"
  evidence_dir=$(CDPATH='' cd -- "$evidence_dir" && pwd)
else
  evidence_dir=$(mktemp -d "${TMPDIR:-/tmp}/uamc-replay.XXXXXXXX")
fi

export ROS_DOMAIN_ID="$domain"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

practice_smoke="$repo_root/ros2_ws/src/uamc_bringup/test/practice_smoke.py"
basic_smoke="$repo_root/ros2_ws/src/uamc_bringup/test/basic_smoke.py"
replay_smoke="$repo_root/ros2_ws/src/uamc_bringup/test/replay_smoke.py"

echo "==> Evidence directory: $evidence_dir"
echo "==> Replay domain: 97 | Live comparison domain: $domain"

# A recording this script makes carries the decision record; one the caller supplies may predate it.
replay_args=()
if [[ -z "$record_dir" ]]; then
  replay_args+=(--require-decision-records)
  scenario=nominal
  smoke_args=()
  smoke_script="$practice_smoke"
  if [[ -n "$marks" ]]; then
    # The white-marked Basic scene: the lane node's camera landmark events are recorded.
    scenario=nominal
    smoke_script="$basic_smoke"
    smoke_args=(--launch-arg "marks=$marks")
    replay_args+=(--require-replayed /perception/landmarks)
    echo '==> Generating fresh white-marked Basic recording for replay'
  elif [[ "$course" == true ]]; then
    scenario=operator_stop
    smoke_args=(--launch-arg course=intermediate --launch-arg obstacle=absent)
    echo '==> Generating fresh course-session recording (Intermediate, operator stop) for replay'
  else
    echo '==> Generating fresh Qualification nominal recording for replay'
  fi
  if [[ -n "$camera_params" ]]; then
    smoke_args+=(--launch-arg detector=true --launch-arg "detector_params=$camera_params" --launch-arg observation=true)
    # A model-less detector would record nothing and pass; the run must carry real detections.
    replay_args+=(--require-replayed /perception/detections --require-replayed /perception/signals)
  fi
  mkdir -p "$evidence_dir/source"
  python3 "$smoke_script" "$scenario" "$evidence_dir/source" "${smoke_args[@]}"
  found=$(find "$evidence_dir/source/$scenario" -mindepth 2 -maxdepth 2 -name session.json -print)
  count=$(printf '%s\n' "$found" | sed '/^$/d' | wc -l)
  if (( count != 1 )); then
    echo "Expected one generated session.json under $evidence_dir/source/$scenario" >&2
    exit 1
  fi
  record_dir=$(dirname -- "$found")
else
  record_dir=$(CDPATH='' cd -- "$record_dir" && pwd)
  if [[ ! -f "$record_dir/session.json" || ! -f "$record_dir/bag/metadata.yaml" ]]; then
    echo "Invalid recording '$record_dir': expected session.json and bag/metadata.yaml." >&2
    exit 1
  fi
fi

echo "==> Running isolated replay verification on $record_dir"
python3 "$replay_smoke" "$record_dir" "$evidence_dir/replay" --expect "$expect" --live "${replay_args[@]}"

echo
echo 'PASSED: Isolated replay verification succeeded.'
echo "Recording:          $record_dir"
echo "Evidence directory: $evidence_dir"
echo "Replay check JSON:  $evidence_dir/replay/check.json"
echo "Replay log:         $evidence_dir/replay/replay.log"
echo "Live isolation log: $evidence_dir/replay/live.log"
