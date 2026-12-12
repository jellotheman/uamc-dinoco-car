#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-ros.sh [--help]
       ./scripts/test-ros.sh --incremental [DIR] [--packages-select PKG...|--packages-above PKG...]
                             [--ctest-jobs N] [--build-only]

Without options (the authoritative gate, also run by CI): a clean ROS 2 Jazzy
build of all workspace packages and every registered gtest and pytest suite in
an isolated environment. Output goes to a fresh directory under
${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX and is kept for inspection
(see log/test-result.txt).

Development options (faster, NOT a substitute for the clean gate):
  --incremental [DIR]      Reuse a persistent build/install/log directory
                           (default: ~/.cache/uamc-ros-ws/<checkout hash>).
                           Every package is rebuilt incrementally.
  --packages-select PKG... Test only these packages (requires --incremental).
  --packages-above PKG...  Test these packages and all that depend on them
                           (requires --incremental).
  --ctest-jobs N           Run up to N tests in parallel inside each package
                           (default 8; the clean gate uses it too. 1 runs the
                           tests one at a time, to isolate a failure).
  --build-only             Build and skip tests (requires --incremental).
  -h, --help               Show this help text and exit.

Environment:
  UAMC_BUILD_JOBS=N        Compile jobs per package (default 4; each C++ job can
                           take 1-1.5 GB, so keep N x 1.5 GB under WSL memory).

Both modes compile through ccache when it is installed. The cache lives in
${CCACHE_DIR:-~/.cache/ccache}, outside every checkout, and paths are hashed
relative to the working directory, so repeated clean builds of one checkout
(a fresh temporary directory each time) reuse it. Different worktrees have
different paths and mostly miss. A cache hit gives the same object file as
compiling, so the clean gate stays a clean build.
EOF
}

script_dir=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)
workspace=$(CDPATH='' cd -- "$script_dir/../ros2_ws" && pwd)

incremental=0
incremental_dir=''
ctest_jobs=8
build_only=0
declare -a select_args=()

while (( $# > 0 )); do
  case "$1" in
    -h|--help)
      usage
      exit 0
      ;;
    --incremental)
      incremental=1
      shift
      if (( $# > 0 )) && [[ "$1" != -* ]]; then
        incremental_dir=$1
        shift
      fi
      ;;
    --packages-select|--packages-above)
      if (( ${#select_args[@]} > 0 )); then
        echo 'Use only one --packages-select or --packages-above option.' >&2
        exit 2
      fi
      select_args=("$1")
      shift
      while (( $# > 0 )) && [[ "$1" != -* ]]; do
        select_args+=("$1")
        shift
      done
      if (( ${#select_args[@]} < 2 )); then
        echo "${select_args[0]} requires at least one package name." >&2
        exit 2
      fi
      ;;
    --ctest-jobs)
      [[ $# -ge 2 && "$2" =~ ^[1-9][0-9]*$ ]] || {
        echo '--ctest-jobs requires a positive integer.' >&2
        exit 2
      }
      ctest_jobs=$2
      shift 2
      ;;
    --build-only)
      build_only=1
      shift
      ;;
    *)
      echo "Unknown argument: $1" >&2
      usage >&2
      exit 2
      ;;
  esac
done

if (( !incremental )) && { (( ${#select_args[@]} > 0 )) || (( build_only )); }; then
  echo '--packages-select, --packages-above and --build-only require --incremental.' >&2
  exit 2
fi

declare -a env_extra=()
# The gate runs in a clean environment; an optional user-prefix NCNN install (see the
# uamc_perception README) is passed through so the NCNN detector backend builds and is tested.
if [[ -n "${UAMC_NCNN_PREFIX:-}" ]]; then
  env_extra+=("UAMC_NCNN_PREFIX=$UAMC_NCNN_PREFIX")
fi
if (( incremental )); then
  if [[ -z "$incremental_dir" ]]; then
    # shellcheck source=lib/incremental.sh
    source "$script_dir/lib/incremental.sh"
    incremental_dir=$(uamc_default_incremental_dir "$workspace")
  fi
  mkdir -p -- "$incremental_dir"
  run_dir=$(CDPATH='' cd -- "$incremental_dir" && pwd)
  # Two runs sharing one build tree would corrupt it.
  exec 9>"$run_dir/.lock"
  if ! flock -n 9; then
    echo "Another incremental run holds $run_dir/.lock." >&2
    exit 1
  fi
  printf 'Incremental output: %s\n' "$run_dir"
else
  run_dir=$(mktemp -d "${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX")
  run_dir=$(CDPATH='' cd -- "$run_dir" && pwd)
  printf 'Verification output: %s\n' "$run_dir"
fi

build_jobs=${UAMC_BUILD_JOBS:-4}
[[ "$build_jobs" =~ ^[1-9][0-9]*$ ]] || { echo 'UAMC_BUILD_JOBS must be a positive integer.' >&2; exit 2; }
if command -v ccache >/dev/null 2>&1; then
  env_extra+=("CCACHE_DIR=${CCACHE_DIR:-${XDG_CACHE_HOME:-$HOME/.cache}/ccache}"
    CCACHE_BASEDIR=/ CCACHE_NOHASHDIR=true)
fi

# Do not inherit sourced overlays, colcon defaults or user package registries.
exec /usr/bin/env -i HOME="$run_dir" PATH=/usr/bin:/bin LANG=C.UTF-8 \
  ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST MAKEFLAGS=-j"$build_jobs" \
  "${env_extra[@]}" \
  /bin/bash -s -- "$workspace" "$run_dir" "$incremental" "$ctest_jobs" "$build_only" \
  "${select_args[@]}" <<'BASH'
set -eo pipefail
workspace=$1
cd -- "$2"
incremental=$3
ctest_jobs=$4
build_only=$5
shift 5
select_args=("$@")

if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
  echo 'ROS 2 Jazzy is required at /opt/ros/jazzy.' >&2
  exit 1
fi
source /opt/ros/jazzy/setup.bash

cmake_args=(-DBUILD_TESTING=ON)
if [[ -n "${CCACHE_DIR:-}" ]]; then
  cmake_args+=(-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi

echo "==> Build: every workspace package ($MAKEFLAGS); one 'Finished <<<' line per package"
# The build always covers the whole workspace so the install tree is never
# stale; in incremental mode unchanged packages cost well under a second each.
colcon --log-base log build --base-paths "$workspace/src" \
  --build-base build --install-base install --executor sequential \
  --event-handlers console_direct+ --cmake-args "${cmake_args[@]}"

if (( build_only )); then
  exit 0
fi

test_args=()
if (( ${#select_args[@]} > 0 )); then
  test_args+=("${select_args[@]}")
fi
# Tests that start ROS nodes run on their own ROS domain (a pinned one, or one picked per run
# by ament_cmake_ros's isolated runner), so they can share the machine. See
# docs/guides/testing.md "Parallel tests".
if (( ctest_jobs > 1 )); then
  test_args+=(--ctest-args -j "$ctest_jobs")
fi

# A reused build tree keeps result files from earlier runs; report only this run.
if (( incremental )); then
  rm -rf build/*/test_results
fi

echo '==> Test: one Finished line per package, then the summary'
# Report available results even if colcon test itself fails.
test_status=0
colcon --log-base log test --base-paths "$workspace/src" \
  --build-base build --install-base install --event-handlers console_direct+ \
  --return-code-on-test-failure "${test_args[@]}" || test_status=$?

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
