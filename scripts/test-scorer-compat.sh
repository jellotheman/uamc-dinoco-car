#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-scorer-compat.sh [--archive-root DIR] [--baseline FILE] [--install-base DIR] [--help]

Compare offline scorer reports against a captured baseline over the frozen
13-recording S6/S7 archive matrix. Use ONLY when modifying offline scorers
(score_basic, score_practice) or archived .msg schemas.

Options:
  --archive-root DIR   Root of the retained S6/S7 evidence archive (or $UAMC_ARCHIVE_ROOT)
  --baseline FILE      Baseline JSON produced by scorer_regression capture (or $UAMC_SCORER_BASELINE)
  --install-base DIR   Prebuilt colcon install directory (default: current overlay or clean temp build)
  -h, --help           Show this help text and exit
EOF
}

archive_root=${UAMC_ARCHIVE_ROOT:-}
baseline=${UAMC_SCORER_BASELINE:-}
install_base=''

while (( $# > 0 )); do
  case "$1" in
    --archive-root)
      [[ $# -ge 2 ]] || { echo '--archive-root requires a directory.' >&2; exit 2; }
      archive_root=$2
      shift 2
      ;;
    --baseline)
      [[ $# -ge 2 ]] || { echo '--baseline requires a file path.' >&2; exit 2; }
      baseline=$2
      shift 2
      ;;
    --install-base)
      [[ $# -ge 2 ]] || { echo '--install-base requires a directory.' >&2; exit 2; }
      install_base=$2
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

if [[ -z "$archive_root" || -z "$baseline" ]]; then
  echo 'Both --archive-root (or UAMC_ARCHIVE_ROOT) and --baseline (or UAMC_SCORER_BASELINE) are required.' >&2
  usage >&2
  exit 2
fi

if [[ ! -d "$archive_root" ]]; then
  echo "Archive root is not a directory: $archive_root" >&2
  exit 1
fi

if [[ ! -f "$baseline" ]]; then
  echo "Baseline file does not exist: $baseline" >&2
  exit 1
fi

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)

echo 'NOTE: test-scorer-compat.sh checks ONLY frozen S6/S7 archived recordings for'
echo '      scorer and .msg schema compatibility. It does NOT test live runtime code.'

temp_ws=''
cleanup_ws() {
  if [[ -n "$temp_ws" && -d "$temp_ws" ]]; then
    rm -rf "$temp_ws"
  fi
}

if [[ -n "$install_base" ]]; then
  if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS 2 Jazzy is required at /opt/ros/jazzy.' >&2
    exit 1
  fi
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
  set +u
  source /opt/ros/jazzy/setup.bash
  install_base=$(CDPATH='' cd -- "$install_base" && pwd)
  if [[ -r "$install_base/local_setup.bash" ]]; then
    source "$install_base/local_setup.bash"
  elif [[ -r "$install_base/setup.bash" ]]; then
    source "$install_base/setup.bash"
  else
    set -u
    echo "Invalid --install-base '$install_base': missing setup.bash/local_setup.bash." >&2
    exit 1
  fi
  set -u
elif ! python3 -c 'import uamc_bringup.archive, uamc_interfaces.msg' >/dev/null 2>&1; then
  if [[ ! -r /opt/ros/jazzy/setup.bash ]]; then
    echo 'ROS 2 Jazzy is required at /opt/ros/jazzy.' >&2
    exit 1
  fi
  unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
  set +u
  source /opt/ros/jazzy/setup.bash
  set -u
  temp_ws=$(mktemp -d "${TMPDIR:-/tmp}/uamc-scorer-ws.XXXXXXXX")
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

exec python3 "$repo_root/ros2_ws/src/uamc_bringup/scripts/scorer_regression" compare \
  --archive-root "$archive_root" \
  --baseline "$baseline"
