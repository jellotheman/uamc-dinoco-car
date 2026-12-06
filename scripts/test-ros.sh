#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-ros.sh [--help]

Run a clean ROS 2 Jazzy build of all workspace packages and execute every
registered gtest and pytest suite in an isolated environment.

Output is written to a fresh directory under ${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX
and kept for inspection (see log/test-result.txt).
EOF
}

if (( $# > 0 )); then
  case "$1" in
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
fi

workspace=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/../ros2_ws" && pwd)
run_dir=$(mktemp -d "${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX")
run_dir=$(CDPATH='' cd -- "$run_dir" && pwd)
printf 'Verification output: %s\n' "$run_dir"

# Do not inherit sourced overlays, colcon defaults or user package registries.
exec /usr/bin/env -i HOME="$run_dir" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MAKEFLAGS=-j2 \
  /bin/bash -s -- "$workspace" "$run_dir" <<'BASH'
set -eo pipefail
workspace=$1
cd -- "$2"

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy is required at /opt/ros/jazzy.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

colcon --log-base log build --base-paths "$workspace/src" \
  --build-base build --install-base install --executor sequential \
  --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=ON

# Report available results even if colcon test itself fails.
test_status=0
colcon --log-base log test --base-paths "$workspace/src" \
  --build-base build --install-base install --event-handlers console_direct+ \
  --return-code-on-test-failure || test_status=$?

result_status=0
colcon --log-base log test-result --test-result-base build --all --verbose 2>&1 \
  | tee log/test-result.txt || result_status=$?
if (( test_status != 0 )); then
  exit "$test_status"
fi
if (( result_status != 0 )); then
  exit "$result_status"
fi

# A successful test command with no result files is not verification.
colcon --log-base log test-result --test-result-base build --all --result-files-only \
  > log/test-result-files.txt
if [[ ! -s log/test-result-files.txt ]]; then
  echo 'No colcon test result files were produced.' >&2
  exit 1
fi
BASH
