#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-sim.sh [quick|basic|qual|all|course|localize|observe|signal|roundabout|parking|intermediate] [--tracker lane_steering|rpp] [--bypass-tracker lane_steering|rpp] [--odom-error none|car_like] [--marks colour|white] [--cases NAME[,NAME...]] [--detector PARAMS [--observation [--no-truth-observer]]] [--install-base DIR | --incremental [DIR]] [--domain ID] [--evidence-dir DIR] [--help]

Run live Gazebo simulation smoke scenarios sequentially and immediately score
each fresh recording against ground truth.

Modes (default: quick):
  quick    Qualification nominal + Basic nominal
  basic    All 6 Basic cases (nominal, uncertain, withheld, prohibited, blocked, stale)
  qual     Qualification nominal, operator_stop, adjacent, input_loss
  all      All qual + basic cases
  course   Intermediate course scene smoke (course:=intermediate): camera, light
           scheduler truth, a lamp that visibly changes colour, and the connected
           route driven by teleport: the truth observer's landmark events, and the
           recording scored per landmark by score_course. The old scenes are not run.

  localize Course matcher check (T5, sim only): the car drives the connected
           Intermediate route (a sim-only route driver, no mission or authority)
           with the sim odometry error (default car_like; --odom-error
           overrides) and the matcher is scored against /sim/truth: along-route
           error at most 0.15 m after each landmark snap and 0.30 m between
           snaps; then a second run with a wrong declared start, whose first
           snap must be rejected. Not part of quick/all.
  signal   Seven signal-junction driving and scoring cases (green, red, yellow,
           unknown, stale, blocked and red_green). Not part of quick/all.
  roundabout  Five roundabout driving and scoring cases (empty ring, wait for a
           ring car, then the first, second and third exit). Not part of quick/all.
  parking  Three sim-only parking cases (free: reverse into the bay between two parked
           cars and finish within the practice criteria; occupied and uncertain: refuse
           with a reason and never enter). Judged from sim truth. Not part of quick/all.
  intermediate  Six sim-only Intermediate runs on the connected route (T12): yield
           at each crosswalk, the signal, the roundabout, then park in the bay between
           two parked cars. nominal: all clear and green; crosswalk: someone on the
           first crosswalk until they leave; red_green: red when reached, then green;
           bypass_blocked: a box where the bypass returns, so the bypass is refused and the run
           stopped (B7); lane_dropout: the lane camera's node frozen for 3 s on the road to the
           ring; the course reference steers with its reason (B8); kerb_pedestrian: a pedestrian
           waits at the first crosswalk's kerb until they leave (B9).
           Perception is the sim truth observer unless --detector is given (unverified
           for this mode). Judged from sim truth. Not part of quick/all.
  observe  Camera observation node check (T8b, sim only): the Intermediate scene with
           the detector and the observation node, the car placed at a series of
           distances in front of each sign and the junction's light. Run twice: with an
           oracle detector (boxes projected from the true poses, which measures voting,
           range and light state alone) and with the configured model (--detector
           PARAMS, default the local COCO smoke model, which measures what it finds).
           Writes numbers to check.json; detection is reported, never asserted. The
           oracle run keeps no recording (it is not camera evidence). Not part of
           quick/all.

Options:
  --tracker NAME       Lane tracker for every case, passed to practice.launch.py as
                       tracker:=NAME: lane_steering (pure pursuit) or rpp (Nav2
                       Regulated Pure Pursuit). Default: the launch default,
                       lane_steering, so the modes run exactly as without it.
  --bypass-tracker NAME
                       Basic bypass tracker, a selection apart from --tracker,
                       passed as bypass_tracker:=NAME: lane_steering (pure
                       pursuit, 0.35 m lookahead) or rpp. Default: the launch
                       default, lane_steering, as before. It only matters to
                       the Basic cases.
  --odom-error NAME    Sim-only odometry error in sim_odom_relay, passed to
                       practice.launch.py as odom_error:=NAME: none (the rebased
                       measured pose) or car_like (a fit to the A4 hand
                       measurements: curvature-dependent speed shortfall, yaw-rate
                       scale and bias). Default: none, so the modes run exactly
                       as without it.
  --marks NAME         Basic paint, passed to practice.launch.py as marks:=NAME: colour
                       (the rehearsal blue stop line, green crosswalk; the default) or
                       white (D6: a white stop bar and white crosswalk stripes, with lane
                       perception detecting white). Only with the basic mode: the
                       Qualification scene has no course marks. Magenta finish in both.
  --cases NAMES        Run only these cases of quick, basic, qual or all, by scenario
                       name, comma separated (e.g. --cases stale,prohibited). A name
                       that is no case of the mode is an error. Order follows the mode.
  --detector PARAMS    Also run the 2-D detector (T8a, sim only), passed to practice.launch.py as
                       detector:=true detector_params:=PARAMS (an object_detector parameter
                       file). Off by default. With observe: the model run's parameters.
  --observation        With --detector: also run the camera observation node (T8b), passed as
                       observation:=true. Off by default; truth remains the default.
  --no-truth-observer  Score only Intermediate nominal with --detector PARAMS --observation.
                       The truth-off kerb hold is a separate, deliberately unscored probe.
  --install-base DIR   Prebuilt colcon install directory (default: clean temp build)
  --incremental [DIR]  Development shortcut: bring the persistent test-ros.sh
                       --incremental workspace up to date (default
                       ~/.cache/uamc-ros-ws/<checkout hash>) and use its
                       install. Not a substitute for the clean gate.
  --domain ID          Unused localhost ROS_DOMAIN_ID, never 97 (default: auto >= 108)
  --evidence-dir DIR   Directory to retain recordings, logs, and scores
  -h, --help           Show this help text and exit
EOF
}

mode=''
install_base=''
incremental=0
incremental_dir=''
domain=''
evidence_dir=''
# practice.launch.py arguments chosen by options, as NAME=VALUE. Both smoke scripts take them
# unchanged (--launch-arg), so a new launch-level option is one validated case below.
declare -a launch_options=()
detector_params=''
observation=0
no_truth_observer=0
case_filter=''

while (( $# > 0 )); do
  case "$1" in
    quick|basic|qual|all|course|localize|observe|signal|roundabout|parking|intermediate)
      if [[ -n "$mode" ]]; then
        echo "Multiple modes specified: '$mode' and '$1'." >&2
        exit 2
      fi
      mode=$1
      shift
      ;;
    --install-base)
      [[ $# -ge 2 ]] || { echo '--install-base requires a directory.' >&2; exit 2; }
      install_base=$2
      shift 2
      ;;
    --incremental)
      incremental=1
      shift
      if (( $# > 0 )) && [[ "$1" != -* ]] && [[ ! "$1" =~ ^(quick|basic|qual|all|course|localize|observe|signal|roundabout|parking|intermediate)$ ]]; then
        incremental_dir=$1
        shift
      fi
      ;;
    --tracker)
      [[ $# -ge 2 ]] || { echo '--tracker requires lane_steering or rpp.' >&2; exit 2; }
      case "$2" in
        lane_steering|rpp) launch_options+=("tracker=$2") ;;
        *) echo "Unknown --tracker '$2' (expected lane_steering or rpp)." >&2; exit 2 ;;
      esac
      shift 2
      ;;
    --bypass-tracker)
      [[ $# -ge 2 ]] || { echo '--bypass-tracker requires lane_steering or rpp.' >&2; exit 2; }
      case "$2" in
        lane_steering|rpp) launch_options+=("bypass_tracker=$2") ;;
        *) echo "Unknown --bypass-tracker '$2' (expected lane_steering or rpp)." >&2; exit 2 ;;
      esac
      shift 2
      ;;
    --odom-error)
      [[ $# -ge 2 ]] || { echo '--odom-error requires none or car_like.' >&2; exit 2; }
      case "$2" in
        none|car_like) launch_options+=("odom_error=$2") ;;
        *) echo "Unknown --odom-error '$2' (expected none or car_like)." >&2; exit 2 ;;
      esac
      shift 2
      ;;
    --cases)
      [[ $# -ge 2 ]] || { echo '--cases requires scenario names, e.g. stale,prohibited.' >&2; exit 2; }
      case_filter=$2
      shift 2
      ;;
    --marks)
      [[ $# -ge 2 ]] || { echo '--marks requires colour or white.' >&2; exit 2; }
      case "$2" in
        colour|white) launch_options+=("marks=$2") ;;
        *) echo "Unknown --marks '$2' (expected colour or white)." >&2; exit 2 ;;
      esac
      shift 2
      ;;
    --detector)
      [[ $# -ge 2 && -f "$2" ]] || { echo '--detector requires an object_detector parameter file.' >&2; exit 2; }
      detector_params=$(realpath -- "$2")
      shift 2
      ;;
    --observation)
      observation=1
      shift
      ;;
    --no-truth-observer)
      no_truth_observer=1
      shift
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

mode=${mode:-quick}
if (( observation )) && [[ -z "$detector_params" && "$mode" != observe ]]; then
  echo '--observation reads the detector: give --detector PARAMS too.' >&2
  exit 2
fi
if (( no_truth_observer )); then
  if [[ "$mode" != intermediate || -z "$detector_params" || "$observation" != 1 ||
        ( -n "$case_filter" && "$case_filter" != nominal ) ]]; then
    echo '--no-truth-observer requires intermediate --detector PARAMS --observation and scores nominal only.' >&2
    exit 2
  fi
  case_filter=nominal
  launch_options+=("truth_observer=false")
fi
if [[ -n "$detector_params" && "$mode" != observe ]]; then
  launch_options+=("detector=true" "detector_params=$detector_params")
  if (( observation )); then
    launch_options+=("observation=true")
  fi
fi
if [[ "$mode" =~ ^(course|localize)$ ]] && [[ -n "$detector_params" ]]; then
  echo "--detector does not apply to the $mode mode." >&2
  exit 2
fi
for option in ${launch_options[@]+"${launch_options[@]}"}; do
  if [[ "$option" == marks=* && "$mode" != basic ]]; then
    echo "--marks applies to the Basic cases only: use it with the basic mode, not '$mode'." >&2
    exit 2
  fi
done
# --cases is checked here, before any build, against the scenario names of the mode.
if [[ -n "$case_filter" ]]; then
  case "$mode" in
    quick) known=' nominal ' ;;
    basic) known=' nominal uncertain withheld prohibited blocked stale ' ;;
    qual) known=' nominal operator_stop adjacent input_loss ' ;;
    all) known=' nominal uncertain withheld prohibited blocked stale operator_stop adjacent input_loss ' ;;
    signal) known=' green red yellow unknown stale blocked red_green ' ;;
    roundabout) known=' empty wait exit1 exit2 exit3 ' ;;
    parking) known=' free occupied uncertain ' ;;
    intermediate) known=' nominal crosswalk red_green bypass_blocked lane_dropout kerb_pedestrian ' ;;
    *) echo "--cases applies to the quick, basic, qual, all, signal, roundabout, parking and intermediate modes, not '${mode:-quick}'." >&2; exit 2 ;;
  esac
  IFS=',' read -r -a wanted_names <<<"$case_filter"
  for name in "${wanted_names[@]}"; do
    [[ "$known" == *" $name "* ]] || { echo "--cases: '$name' is no case of the $mode mode." >&2; exit 2; }
  done
fi
repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=lib/render.sh
source "$repo_root/scripts/lib/render.sh"
uamc_render_setup

if (( incremental )); then
  if [[ -n "$install_base" ]]; then
    echo 'Use either --install-base or --incremental, not both.' >&2
    exit 2
  fi
  if [[ -z "$incremental_dir" ]]; then
    # shellcheck source=lib/incremental.sh
    source "$repo_root/scripts/lib/incremental.sh"
    incremental_dir=$(uamc_default_incremental_dir "$repo_root/ros2_ws")
  fi
  echo "==> Updating incremental workspace $incremental_dir"
  "$repo_root/scripts/test-ros.sh" --incremental "$incremental_dir" --build-only
  install_base="$incremental_dir/install"
fi

validate_domain() {
  local value=$1
  if [[ ! "$value" =~ ^(0|[1-9][0-9]*)$ ]] || (( value > 232 )); then
    echo "ROS_DOMAIN_ID must be a canonical decimal integer between 0 and 232 (got '$value')." >&2
    return 1
  fi
  if (( value == 97 )); then
    echo 'ROS_DOMAIN_ID 97 is reserved for isolated replay and cannot be used for live simulation.' >&2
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

if [[ -n "$domain" ]]; then
  validate_domain "$domain"
else
  domain=$(pick_unused_domain) || {
    echo 'Could not find an unused live ROS_DOMAIN_ID.' >&2
    exit 1
  }
fi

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
  temp_ws=$(mktemp -d "${TMPDIR:-/tmp}/uamc-sim-ws.XXXXXXXX")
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
  evidence_dir=$(mktemp -d "${TMPDIR:-/tmp}/uamc-sim.XXXXXXXX")
fi

export ROS_DOMAIN_ID="$domain"
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

bringup_prefix=$(ros2 pkg prefix uamc_bringup)
score_practice="$bringup_prefix/lib/uamc_bringup/score_practice"
score_basic="$bringup_prefix/lib/uamc_bringup/score_basic"
practice_smoke="$repo_root/ros2_ws/src/uamc_bringup/test/practice_smoke.py"
basic_smoke="$repo_root/ros2_ws/src/uamc_bringup/test/basic_smoke.py"

# Each launch option becomes one --launch-arg for the smoke script.
declare -a smoke_options=()
for option in ${launch_options[@]+"${launch_options[@]}"}; do
  smoke_options+=(--launch-arg "$option")
done

if [[ "$mode" == 'course' ]]; then
  echo "==> [course] intermediate scene smoke"
  python3 "$repo_root/ros2_ws/src/uamc_sim/test/course_smoke.py" "$evidence_dir/course/intermediate"
  echo "==> course smoke passed (frames and check.json in $evidence_dir/course/intermediate)"
  exit 0
fi

if [[ "$mode" == 'observe' ]]; then
  smoke="$repo_root/ros2_ws/src/uamc_bringup/test/observation_smoke.py"
  model_args=()
  [[ -n "$detector_params" ]] && model_args=(--detector-params "$detector_params")
  echo "==> [observe] oracle detector (perfect boxes from the true poses): the observation step alone"
  python3 "$smoke" "$evidence_dir/observe/oracle" --detector oracle
  echo "==> [observe] configured model: what it finds and what the observation node makes of it"
  python3 "$smoke" "$evidence_dir/observe/model" --detector model ${model_args[@]+"${model_args[@]}"}
  echo "==> observe checks ran (numbers in $evidence_dir/observe/*/check.json, the model run's recording beside them)"
  exit 0
fi

if [[ "$mode" == 'localize' ]]; then
  odom_error=car_like
  tracker=rpp
  for option in ${launch_options[@]+"${launch_options[@]}"}; do
    [[ "$option" == odom_error=* ]] && odom_error=${option#odom_error=}
    [[ "$option" == tracker=* ]] && tracker=${option#tracker=}
  done
  smoke="$repo_root/ros2_ws/src/uamc_bringup/test/localize_smoke.py"
  echo "==> [localize] route drive, odom_error=$odom_error"
  python3 "$smoke" "$evidence_dir/localize/nominal" --odom-error "$odom_error" --tracker "$tracker"
  echo "==> [localize] wrong declared start (start_junction), odom_error=$odom_error"
  python3 "$smoke" "$evidence_dir/localize/wrong_start" --odom-error "$odom_error" --tracker "$tracker" \
    --declared-start start_junction
  echo "==> localize checks passed (recordings, scores and check.json in $evidence_dir/localize)"
  exit 0
fi

declare -a cases=()
case "$mode" in
  quick)
    cases=('qual:nominal' 'basic:nominal')
    ;;
  basic)
    cases=('basic:nominal' 'basic:uncertain' 'basic:withheld' 'basic:prohibited' 'basic:blocked' 'basic:stale')
    ;;
  qual)
    cases=('qual:nominal' 'qual:operator_stop' 'qual:adjacent' 'qual:input_loss')
    ;;
  signal)
    cases=('signal:green' 'signal:red' 'signal:yellow' 'signal:unknown' 'signal:stale' 'signal:blocked' 'signal:red_green')
    ;;
  roundabout)
    cases=('roundabout:empty' 'roundabout:wait' 'roundabout:exit1' 'roundabout:exit2' 'roundabout:exit3')
    ;;
  parking)
    cases=('parking:free' 'parking:occupied' 'parking:uncertain')
    ;;
  intermediate)
    cases=('intermediate:nominal' 'intermediate:crosswalk' 'intermediate:red_green' 'intermediate:bypass_blocked' 'intermediate:lane_dropout' 'intermediate:kerb_pedestrian')
    ;;
  all)
    cases=(
      'qual:nominal' 'qual:operator_stop' 'qual:adjacent' 'qual:input_loss'
      'basic:nominal' 'basic:uncertain' 'basic:withheld' 'basic:prohibited' 'basic:blocked' 'basic:stale'
    )
    ;;
esac

if [[ -n "$case_filter" ]]; then
  IFS=',' read -r -a wanted <<<"$case_filter"
  declare -a picked=()
  for spec in "${cases[@]}"; do
    for name in "${wanted[@]}"; do
      [[ "${spec#*:}" == "$name" ]] && picked+=("$spec")
    done
  done
  cases=("${picked[@]}")
fi

find_record_dir() {
  local case_dir=$1
  local found
  found=$(find "$case_dir" -mindepth 2 -maxdepth 2 -name session.json -print)
  local count
  count=$(printf '%s\n' "$found" | sed '/^$/d' | wc -l)
  if (( count != 1 )); then
    return 1
  fi
  dirname -- "$found"
}

declare -a summary_suite=()
declare -a summary_case=()
declare -a summary_status=()
declare -a summary_detail=()
failures=0

echo "==> Running mode '$mode' on ROS_DOMAIN_ID=$domain (localhost)"
if (( ${#launch_options[@]} > 0 )); then
  echo "==> Launch options: ${launch_options[*]}"
fi
echo "==> Evidence directory: $evidence_dir"

# One short progress line per case, so a run's log shows how far it has got.
case_total=${#cases[@]}
case_index=0
case_started=$SECONDS
report_case() {
  local n=${#summary_status[@]}
  (( n > 0 )) || return 0
  echo "==> [$case_index/$case_total] ${summary_suite[n-1]} ${summary_case[n-1]}: ${summary_status[n-1]} ($((SECONDS - case_started)) s)"
}

for spec in "${cases[@]}"; do
  report_case
  suite=${spec%%:*}
  scenario=${spec#*:}
  case_parent="$evidence_dir/$suite"
  case_dir="$case_parent/$scenario"
  mkdir -p "$case_parent"
  case_index=$((case_index + 1))
  case_started=$SECONDS

  echo
  echo "==> [$case_index/$case_total] [$suite] $scenario"

  if [[ -e "$case_dir" ]]; then
    summary_suite+=("$suite")
    summary_case+=("$scenario")
    summary_status+=('FAIL')
    summary_detail+=("evidence path already exists: $case_dir")
    failures=$((failures + 1))
    continue
  fi

  if [[ "$suite" == 'signal' || "$suite" == 'roundabout' || "$suite" == 'parking' || "$suite" == 'intermediate' ]]; then
    if ! python3 "$repo_root/ros2_ws/src/uamc_bringup/test/${suite}_smoke.py" "$scenario" "$case_parent" ${smoke_options[@]+"${smoke_options[@]}"}; then
      echo "==> $suite $scenario failed; inspect $case_dir/launch.log and check.json" >&2
      exit 1
    fi
    if ! record_dir=$(find_record_dir "$case_dir"); then
      echo "==> $suite $scenario has no unique recording" >&2
      exit 1
    fi
    if ! "$bringup_prefix/lib/uamc_bringup/score_${suite}" "$record_dir" --probe "$case_dir/check.json" > "$case_dir/score.json"; then
      echo "==> $suite $scenario scoring failed; inspect $case_dir/score.json" >&2
      exit 1
    fi
    summary_suite+=("$suite")
    summary_case+=("$scenario")
    summary_status+=('PASS')
    summary_detail+=("recording and $suite geometry passed")
    continue
  fi

  if [[ "$suite" == 'qual' ]]; then
    smoke_rc=0
    python3 "$practice_smoke" "$scenario" "$case_parent" ${smoke_options[@]+"${smoke_options[@]}"} || smoke_rc=$?
    if (( smoke_rc != 0 )); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("practice_smoke exited $smoke_rc (see $case_dir/launch.log)")
      failures=$((failures + 1))
      continue
    fi

    if ! record_dir=$(find_record_dir "$case_dir"); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("missing unique session.json in $case_dir")
      failures=$((failures + 1))
      continue
    fi

    score_file="$case_dir/score.json"
    case "$scenario" in
      nominal)
        expect_flag='completed'
        ;;
      operator_stop|adjacent)
        expect_flag='cancelled'
        ;;
      input_loss)
        expect_flag='faulted'
        ;;
      *)
        echo "Unsupported qualification scenario: $scenario" >&2
        exit 2
        ;;
    esac

    score_rc=0
    "$score_practice" "$record_dir" --expect "$expect_flag" > "$score_file" || score_rc=$?
    if (( score_rc != 0 )); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("score_practice --expect $expect_flag exited $score_rc (see $score_file)")
      failures=$((failures + 1))
      continue
    fi

    if ! verify_msg=$(python3 - "$scenario" "$case_dir/check.json" "$score_file" <<'PY'
import json
import sys

scenario, check_path, score_path = sys.argv[1:]
score = json.loads(open(score_path, encoding='utf-8').read())
check = json.loads(open(check_path, encoding='utf-8').read())

if scenario == 'nominal':
    if score.get('geometry_pass') is not True:
        raise SystemExit(f"geometry_pass is {score.get('geometry_pass')!r}")
    print(f"completed geometry_pass=true clearance={score.get('finish_clearance_m', 0):.3f}m")
elif scenario == 'operator_stop':
    outcomes = [r.get('outcome') for r in score.get('results', [])]
    if outcomes != [2]:
        raise SystemExit(f'expected outcome [2], got {outcomes!r}')
    print('cancelled outcome=2')
elif scenario == 'input_loss':
    outcomes = [r.get('outcome') for r in score.get('results', [])]
    if outcomes != [3]:
        raise SystemExit(f'expected outcome [3], got {outcomes!r}')
    print('faulted outcome=3')
elif scenario == 'adjacent':
    if check.get('outcome') != 2 or float(check.get('progress_m', 0.0)) < 3.9:
        raise SystemExit(f"unexpected check.json: outcome={check.get('outcome')!r} progress={check.get('progress_m')!r}")
    outcomes = [r.get('outcome') for r in score.get('results', [])]
    if score.get('obstacle') != 'adjacent' or outcomes != [2] or score.get('geometry_pass') is True:
        raise SystemExit(f"adjacent produced invalid completion: obstacle={score.get('obstacle')!r} outcomes={outcomes!r}")
    print(f"adjacent cleared progress={check.get('progress_m', 0):.2f}m no obstacle completion")
PY
    ); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("score validation failed: $verify_msg")
      failures=$((failures + 1))
      continue
    fi

    summary_suite+=("$suite")
    summary_case+=("$scenario")
    summary_status+=('PASS')
    summary_detail+=("$verify_msg")

  else
    smoke_rc=0
    python3 "$basic_smoke" "$scenario" "$case_parent" ${smoke_options[@]+"${smoke_options[@]}"} || smoke_rc=$?
    if (( smoke_rc != 0 )); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("basic_smoke exited $smoke_rc (see $case_dir/launch.log)")
      failures=$((failures + 1))
      continue
    fi

    if [[ ! -f "$case_dir/check.json" ]]; then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("missing $case_dir/check.json")
      failures=$((failures + 1))
      continue
    fi

    if ! record_dir=$(find_record_dir "$case_dir"); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("missing unique session.json in $case_dir")
      failures=$((failures + 1))
      continue
    fi

    score_file="$case_dir/score.json"
    score_rc=0
    "$score_basic" "$record_dir" --probe "$case_dir/check.json" > "$score_file" || score_rc=$?
    if (( score_rc != 0 )); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("score_basic exited $score_rc (see $score_file)")
      failures=$((failures + 1))
      continue
    fi

    if ! verify_msg=$(python3 - "$score_file" <<'PY'
import json
import sys

score = json.loads(open(sys.argv[1], encoding='utf-8').read())
if score.get('pass') is not True:
    raise SystemExit(f"pass={score.get('pass')!r} error={score.get('error')!r}")
print(f"pass=true progress={score.get('progress_m', 0):.2f}m")
PY
    ); then
      summary_suite+=("$suite")
      summary_case+=("$scenario")
      summary_status+=('FAIL')
      summary_detail+=("score validation failed: $verify_msg")
      failures=$((failures + 1))
      continue
    fi

    summary_suite+=("$suite")
    summary_case+=("$scenario")
    summary_status+=('PASS')
    summary_detail+=("$verify_msg")
  fi
done
report_case

echo
echo '=== Simulation + Scoring Summary ==='
printf '%-8s %-16s %-6s %s\n' 'Suite' 'Case' 'Result' 'Details'
printf '%-8s %-16s %-6s %s\n' '-----' '----' '------' '-------'
for idx in "${!summary_case[@]}"; do
  printf '%-8s %-16s %-6s %s\n' \
    "${summary_suite[$idx]}" "${summary_case[$idx]}" "${summary_status[$idx]}" "${summary_detail[$idx]}"
done
echo
echo "Evidence directory: $evidence_dir"
echo "ROS_DOMAIN_ID used: $domain"

if (( failures > 0 )); then
  echo "FAILED: $failures of ${#summary_case[@]} case(s) failed." >&2
  exit 1
fi
echo "PASSED: all ${#summary_case[@]} case(s) passed."
