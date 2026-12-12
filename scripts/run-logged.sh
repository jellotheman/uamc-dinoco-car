#!/bin/bash
# Run a long check with the full output in a log file and only short progress
# lines on the terminal, so a background task's output shows how far it has got.
#   ./scripts/run-logged.sh LOG_FILE COMMAND [ARGS...]
# Shown: '==>' step lines, colcon's per-package 'Starting >>>'/'Finished <<<'/
# 'Failed <<<' lines, one line per finished ctest test (N/M Test #k ... Passed),
# summaries and errors. Exits with COMMAND's exit code.
set -uo pipefail
if (( $# < 2 )); then
  sed -n '2,7p' "$0" >&2
  exit 2
fi
log=$1
shift
mkdir -p -- "$(dirname -- "$log")"
echo "==> $(date +%H:%M:%S) start: $* (full log: $log)"
start=$SECONDS
PYTHONUNBUFFERED=1 "$@" 2>&1 | tee -- "$log" \
  | grep --line-buffered -E '^(==>|=== |Starting >>>|Finished <<<|Failed +<<<| *[0-9]+/[0-9]+ Test +#|Aborted|Summary:|Clean workspace build failed|.*(FAIL|PASS) )' \
  | while IFS= read -r line; do printf '%s %s\n' "$(date +%H:%M:%S)" "$line"; done
rc=${PIPESTATUS[0]}
echo "==> $(date +%H:%M:%S) done: exit $rc after $((SECONDS - start)) s (full log: $log)"
exit "$rc"
