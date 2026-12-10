#!/bin/bash
# Run car_probe inside the Pi's ROS container against the running physical graph and copy the
# JSON summary out. Run it on the Pi host while practice.launch.py (environment:=physical) is up.
set -euo pipefail

usage() {
  cat <<'USAGE'
Usage: ./scripts/car-probe.sh [--container NAME] [--repo-in-container DIR] [--domain ID]
                              [--out FILE] [--seconds N] [--strict] [--dry-run] [--help]

Runs `ros2 run uamc_bringup car_probe` with docker exec in the container (default uamc-jazzy),
in the ROS domain of the launch (--domain; default the container's ROS_DOMAIN_ID, else 0), and
writes the JSON summary to FILE on the host (default car_probe-<UTC time>.json in the current
directory). --seconds (default 20) and --strict are passed to car_probe. --dry-run prints the
docker command and does nothing else. Exit status is car_probe's (3 with --strict if a required
stream is silent or a diagnostic is ERROR), 2 for a usage error.
USAGE
}

container=uamc-jazzy
repo=/home/dinoco123/uamc-dinoco-car
domain=''
out=''
seconds=20
strict=0
dry_run=0

while (( $# > 0 )); do
  case "$1" in
    --container) [[ $# -ge 2 ]] || { echo '--container requires a name.' >&2; exit 2; }; container=$2; shift 2 ;;
    --repo-in-container) [[ $# -ge 2 ]] || { echo '--repo-in-container requires a path.' >&2; exit 2; }; repo=$2; shift 2 ;;
    --domain)
      [[ $# -ge 2 && "$2" =~ ^[0-9]+$ ]] || { echo '--domain requires a number.' >&2; exit 2; }
      domain=$2; shift 2 ;;
    --out) [[ $# -ge 2 ]] || { echo '--out requires a file.' >&2; exit 2; }; out=$2; shift 2 ;;
    --seconds)
      [[ $# -ge 2 && "$2" =~ ^[0-9]+([.][0-9]+)?$ ]] || { echo '--seconds requires a number.' >&2; exit 2; }
      seconds=$2; shift 2 ;;
    --strict) strict=1; shift ;;
    --dry-run) dry_run=1; shift ;;
    -h|--help) usage; exit 0 ;;
    *) echo "Unknown argument: $1" >&2; usage >&2; exit 2 ;;
  esac
done

[[ -n $out ]] || out="car_probe-$(date -u +%Y%m%dT%H%M%SZ).json"
env_domain=''
[[ -z $domain ]] || env_domain="export ROS_DOMAIN_ID=$domain && "
strict_flag=''
(( strict )) && strict_flag='--strict'
inner="source /opt/ros/jazzy/setup.bash && source ros2_ws/install/setup.bash && ${env_domain}ros2 run uamc_bringup car_probe --seconds $seconds --out - $strict_flag"

if (( dry_run )); then
  printf '+ docker exec -w %s %s bash -c "%s" > %s\n' "$repo" "$container" "$inner" "$out"
  exit 0
fi

command -v docker >/dev/null || { echo 'docker is not installed on this machine; run this on the Pi host.' >&2; exit 1; }
status=0
docker exec -w "$repo" "$container" bash -c "$inner" > "$out" || status=$?
if [[ -s $out ]]; then echo "car_probe summary written to $out" >&2; fi
exit "$status"
