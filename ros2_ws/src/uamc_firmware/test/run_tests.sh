#!/usr/bin/env bash
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
TMP_DIR="$(mktemp -d)"
trap 'rm -rf "$TMP_DIR"' EXIT

CXX="${CXX:-g++}"

# The repository's default is what the operator uploads: the DRIVE build, with no switch to edit.
printf '#include "config.h"\nstatic_assert(UAMC_ENABLE_DRIVE == 1, "DRIVE must be the default build");\nint main() {}\n' \
  > "$TMP_DIR/default_switch.cpp"
"$CXX" -std=c++17 -I"$SCRIPT_DIR/../dinoco_esp32" "$TMP_DIR/default_switch.cpp" -o "$TMP_DIR/default_switch"

for variant in 0 1; do
  bin="$TMP_DIR/test_firmware_pwm_${variant}"
  "$CXX" -std=c++17 -Wall -Wextra -Werror \
    "-DUAMC_ENABLE_DRIVE=${variant}" \
    -I"$SCRIPT_DIR/mocks" \
    "$SCRIPT_DIR/test_firmware.cpp" \
    -o "$bin"
  "$bin"
done

mkdir -p "$TMP_DIR/transcripts/default" "$TMP_DIR/transcripts/drive"
"$TMP_DIR/test_firmware_pwm_0" --emit-dir "$TMP_DIR/transcripts/default"
"$TMP_DIR/test_firmware_pwm_1" --emit-dir "$TMP_DIR/transcripts/drive"

UAMC_FIRMWARE_TRANSCRIPTS_DIR="$TMP_DIR/transcripts" \
  python3 -m unittest discover -s "$SCRIPT_DIR" -p 'test_*.py' -v
