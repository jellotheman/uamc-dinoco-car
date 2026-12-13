#!/bin/bash
# Set up the ROS 2 Jazzy container on the Pi for the physical practice launch: install the
# workspace dependencies, build, and print a check list. Run it on the Pi host (not in the
# container); every ROS step goes through `docker exec`.
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/pi-setup.sh [--container NAME] [--repo-in-container DIR] [--jobs N]
                             [--with-tests] [--no-ccache] [--skip-deps] [--skip-build] [--check-only]
                             [--dry-run] [--help]

On the Pi host, after `git pull` of the A6-phys branch:

  1. installs, as root in the container, the build tools and (rosdep) every dependency the
     workspace declares (uamc_bringup and uamc_tracking_nav2 package.xml): the Nav2 controller
     packages the RPP tracker needs (ros-jazzy-nav2-controller,
     ros-jazzy-nav2-regulated-pure-pursuit-controller), robot_localization and the rest. The
     apt ros-jazzy-usb-cam is installed only for its dependencies: its 0.8.1 stamps images wrong
     and must not be the one that runs (step 2);
  2. imports the pinned driver sources into ros2_ws/src/external (ros2_ws/pi-drivers.repos:
     rplidar_ros, and usb_cam at the upstream commit that fixes the 0.8.1 timestamp shift bug)
     on every run, so an existing clone is moved to the pinned commit. The setup applies the
     C1 scan correction before building the overlay on /opt/ros/jazzy;
  3. builds with `colcon build --symlink-install`, one package at a time and MAKEFLAGS=-jN
     (default N=2) so a Pi 5 neither runs out of memory nor throttles; tests are not built unless
     --with-tests. The build goes through ccache (installed in step 1; cache in
     /home/dinoco123/.cache/ccache, capped at 5G, on the host-mounted container home so it
     survives a recreated container), so a rebuild after a small change or a clean `build/`
     reuses earlier compiles. --no-ccache builds without it;
  4. prints a check list: apt policy of the Nav2 controller, RPP and usb_cam packages, whether
     the ROS packages resolve (usb_cam must resolve to ros2_ws/install, not /opt/ros/jazzy),
     `ls -l /dev/serial/by-id /dev/v4l/by-id` on the host and in the
     container, ccache's statistics (when ccache is used), whether /dev/video0 in the container is the webcam's by-id node, and whether the
     two calibration files are in the config directory.

Options:
  --container NAME          Docker container (default uamc-jazzy).
  --repo-in-container DIR   Checkout path inside the container (default
                            /home/dinoco123/uamc-dinoco-car).
  --jobs N                  make parallelism for the build (default 2).
  --with-tests              Build with BUILD_TESTING=ON (slower; the default turns it off).
  --no-ccache               Build without ccache, and do not install it.
  --skip-deps               Skip steps 1 and 2.
  --skip-build              Skip step 3.
  --check-only              Only print the check list (same as --skip-deps --skip-build).
  --dry-run                 Print every docker command instead of running it.
  -h, --help                Show this text.

Exit status: 0 when every check passes, 1 when a step failed or a check did not pass (the full
list is still printed), 2 for a usage error. Passing proves the container can run the launch,
not that the car is ready to drive.
EOF
}

container=uamc-jazzy
repo=/home/dinoco123/uamc-dinoco-car
jobs=2
with_tests=0
use_ccache=1
skip_deps=0
skip_build=0
dry_run=0
# ccache lives under the container home, a host directory, so it survives a recreated container.
ccache_dir=/home/dinoco123/.cache/ccache
ccache_size=5G
# Overridable for tests: where the host's device nodes are.
dev_root=${UAMC_DEV_ROOT:-/dev}

while (( $# > 0 )); do
  case "$1" in
    --container) [[ $# -ge 2 ]] || { echo '--container requires a name.' >&2; exit 2; }; container=$2; shift 2 ;;
    --repo-in-container) [[ $# -ge 2 ]] || { echo '--repo-in-container requires a path.' >&2; exit 2; }; repo=$2; shift 2 ;;
    --jobs)
      [[ $# -ge 2 && "$2" =~ ^[1-9][0-9]*$ ]] || { echo '--jobs requires a positive integer.' >&2; exit 2; }
      jobs=$2; shift 2 ;;
    --with-tests) with_tests=1; shift ;;
    --no-ccache) use_ccache=0; shift ;;
    --skip-deps) skip_deps=1; shift ;;
    --skip-build) skip_build=1; shift ;;
    --check-only) skip_deps=1; skip_build=1; shift ;;
    --dry-run) dry_run=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

failures=0
problem() { printf '[FAIL] %s\n' "$1"; failures=$((failures + 1)); }
good() { printf '[ ok ] %s\n' "$1"; }

# Run a docker command, or only print it with --dry-run.
docker_run() {
  if (( dry_run )); then
    printf '+ docker %s\n' "$*"
    return 0
  fi
  docker "$@"
}

# Run a shell snippet in the container as the Pi user (or root with $1 = root).
in_container() {
  local user=$1 script=$2
  local ros="source /opt/ros/jazzy/setup.bash"
  if [[ $user == root ]]; then
    docker_run exec -u 0 -w "$repo" "$container" bash -c "$ros && $script"
  else
    docker_run exec -w "$repo" "$container" bash -c "$ros && $script"
  fi
}

# Output of a container command, for the check list (empty and nonzero status if it fails).
container_output() {
  if (( dry_run )); then
    printf '+ docker exec %s bash -c "%s"\n' "$container" "$1" >&2
    return 0
  fi
  docker exec -w "$repo" "$container" bash -c "$1" 2>&1
}

if ! (( dry_run )); then
  command -v docker >/dev/null || { echo 'docker is not installed on this machine; run this on the Pi host.' >&2; exit 1; }
  state=$(docker inspect -f '{{.State.Running}}' "$container" 2>/dev/null || true)
  if [[ $state != true ]]; then
    echo "Container $container is not running (docker start $container, or create it: see the bringup README, \"On the Pi\")." >&2
    exit 1
  fi
fi

echo "== Pi setup: container $container, checkout $repo"

if (( ! skip_deps )); then
  echo '== 1. Dependencies (as root in the container; the first run takes several minutes)'
  in_container root 'apt-get update && apt-get install -y python3-vcstool python3-colcon-common-extensions python3-rosdep git' \
    || problem 'apt-get install of the build tools failed'
  if (( use_ccache )); then
    in_container root 'apt-get install -y ccache' || problem 'apt-get install of ccache failed'
  fi
  in_container root '[[ -f /etc/ros/rosdep/sources.list.d/20-default.list ]] || rosdep init; rosdep update --rosdistro jazzy' \
    || problem 'rosdep init/update failed'
  in_container root 'cd ros2_ws && rosdep install --from-paths src --ignore-src --rosdistro jazzy -y' \
    || problem 'rosdep install failed'
  echo '== 2. Pi driver sources (rplidar_ros, usb_cam at the pinned commit)'
  # Every run: vcs import fetches and checks out the pinned version of an existing clone too.
  in_container user 'cd ros2_ws && mkdir -p src/external && vcs import src/external < pi-drivers.repos' \
    || { problem 'importing ros2_ws/pi-drivers.repos failed'; skip_build=1; }
fi

if (( ! skip_deps || ! skip_build )); then
  # The pinned Slamtec source uses CRLF. The patch leaves one whitespace-only
  # vendor line between hunks. Require the exact pin and a clean source file
  # before applying these zero-context hunks.
  in_container user '
    patch=ros2_ws/driver-patches/rplidar-c1-scan.patch
    driver=ros2_ws/src/external/rplidar_ros
    prefix=$(git -C "$driver" rev-parse --show-prefix) &&
      test -z "$prefix" &&
      test "$(git -C "$driver" rev-parse HEAD)" = 24cc9b6dea97e045bda1408eaa867ce730fd3fc3 ||
      { echo "RPLIDAR checkout is missing or at the wrong revision. Run Pi setup without --skip-deps." >&2; exit 1; }
    if git -C "$driver" diff HEAD --quiet -- src/rplidar_node.cpp; then
      git -C "$driver" apply --unidiff-zero --ignore-space-change - < "$patch"
    else
      git -C "$driver" apply --unidiff-zero --ignore-space-change --reverse --check - < "$patch"
    fi' || { problem 'applying the pinned RPLIDAR C1 scan correction failed'; skip_build=1; }
fi

if (( ! skip_build )); then
  echo "== 3. Build (MAKEFLAGS=-j$jobs, one package at a time)"
  testing=OFF
  (( with_tests )) && testing=ON
  if (( use_ccache )); then
    in_container user "command -v ccache >/dev/null || { echo 'ccache is not installed in the container: run without --skip-deps, or pass --no-ccache' >&2; exit 1; }; export CCACHE_DIR=$ccache_dir CCACHE_MAXSIZE=$ccache_size && mkdir -p \$CCACHE_DIR && cd ros2_ws && MAKEFLAGS=-j$jobs colcon build --symlink-install --executor sequential --cmake-args -DBUILD_TESTING=$testing -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache" \
      || problem 'colcon build failed (with ccache)'
  else
    in_container user "cd ros2_ws && MAKEFLAGS=-j$jobs colcon build --symlink-install --executor sequential --cmake-args -DBUILD_TESTING=$testing" \
      || problem 'colcon build failed'
  fi
fi

echo '== Check list'
packages=(ros-jazzy-nav2-controller ros-jazzy-nav2-regulated-pure-pursuit-controller ros-jazzy-usb-cam)
for package in "${packages[@]}"; do
  policy=$(container_output "apt-cache policy $package" || true)
  if (( dry_run )); then
    continue
  fi
  installed=$(sed -n 's/^ *Installed: *//p' <<<"$policy" | head -n 1)
  candidate=$(sed -n 's/^ *Candidate: *//p' <<<"$policy" | head -n 1)
  if [[ -n $installed && $installed != '(none)' ]]; then
    good "apt: $package $installed (candidate $candidate)"
  else
    problem "apt: $package is not installed (installed: ${installed:-unknown}, candidate: ${candidate:-none}); run without --skip-deps"
  fi
done

ros_packages=(uamc_bringup uamc_tracking_nav2 usb_cam rplidar_ros nav2_regulated_pure_pursuit_controller)
for package in "${ros_packages[@]}"; do
  if (( dry_run )); then
    container_output "source ros2_ws/install/setup.bash && ros2 pkg prefix $package" >/dev/null
    continue
  fi
  if prefix=$(container_output "source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && ros2 pkg prefix $package"); then
    if [[ $package == usb_cam && $prefix == /opt/ros/jazzy* ]]; then
      problem "ros: usb_cam resolves to $prefix, the apt build (0.8.1) whose image stamps are wrong by a random 0-1 s (buggy); the pinned source build from ros2_ws/pi-drivers.repos must be in ros2_ws/install (run without --skip-deps and --skip-build)"
    elif [[ $package == usb_cam && $prefix != */ros2_ws/install/usb_cam ]]; then
      problem "ros: usb_cam resolves to $prefix, not the workspace overlay (.../ros2_ws/install/usb_cam)"
    else
      good "ros: $package at $prefix"
    fi
  else
    problem "ros: package $package does not resolve in the container (build not done or incomplete)"
  fi
done

if (( use_ccache )); then
  echo "-- ccache -s (container, cache $ccache_dir)"
  if (( dry_run )); then
    container_output "CCACHE_DIR=$ccache_dir ccache -s" >/dev/null
  else
    container_output "CCACHE_DIR=$ccache_dir ccache -s" || echo '(ccache is not installed in the container, or has no statistics yet)'
  fi
fi

echo '-- ls -l /dev/serial/by-id /dev/v4l/by-id (host)'
ls -l "$dev_root/serial/by-id" "$dev_root/v4l/by-id" 2>&1 || true
echo "-- ls -l /dev/serial/by-id /dev/v4l/by-id /dev/video0 (container $container)"
if (( dry_run )); then
  container_output 'ls -l /dev/serial/by-id /dev/v4l/by-id /dev/video0' >/dev/null
else
  container_output 'ls -l /dev/serial/by-id /dev/v4l/by-id /dev/video0' || true
fi

# /dev/video0 in the container must be the webcam: usb_cam cannot open a by-id link (it turns
# the link into /video0), so the profile names /dev/video0 and the container maps the webcam's
# stable by-id node to that name.
if (( ! dry_run )); then
  webcam_nodes=()
  if [[ -d $dev_root/v4l/by-id ]]; then
    for node in "$dev_root"/v4l/by-id/*-video-index0; do
      [[ -e $node ]] && webcam_nodes+=("$node")
    done
  fi
  inside=$(container_output 'stat -L -c "%t:%T" /dev/video0' || true)
  if (( ${#webcam_nodes[@]} == 0 )); then
    problem 'camera: no /dev/v4l/by-id/*-video-index0 on the host (is the webcam plugged in?)'
  elif [[ ! $inside =~ ^[0-9a-f]+:[0-9a-f]+$ ]]; then
    problem "camera: /dev/video0 does not exist in the container. Recreate it with: --device ${webcam_nodes[0]}:/dev/video0 --group-add video (bringup README, \"On the Pi\")"
  else
    matched=''
    for node in "${webcam_nodes[@]}"; do
      outside=$(stat -L -c '%t:%T' "$node")
      if [[ $outside == "$inside" ]]; then
        matched=$node
      fi
    done
    if [[ -n $matched ]]; then
      good "camera: /dev/video0 in the container is $matched (device $inside)"
    else
      problem "camera: /dev/video0 in the container (device $inside) is not the webcam's by-id node (${webcam_nodes[*]}); recreate the container with --device ${webcam_nodes[0]}:/dev/video0"
    fi
  fi
fi

for file in camera_calibration.yaml actuator_calibration.yaml; do
  if (( dry_run )); then
    container_output "test -f ros2_ws/src/uamc_bringup/config/$file" >/dev/null
    continue
  fi
  if container_output "test -f ros2_ws/src/uamc_bringup/config/$file" >/dev/null; then
    good "calibration: config/$file present"
  else
    problem "calibration: ros2_ws/src/uamc_bringup/config/$file is missing (camera: A6-phys T9; actuator: T10). The physical launch refuses to start without it"
  fi
done

if (( dry_run )); then
  echo '(dry run: nothing was executed)'
  exit 0
fi
if (( failures > 0 )); then
  echo "== $failures check(s) failed."
  exit 1
fi
echo '== All checks passed.'
