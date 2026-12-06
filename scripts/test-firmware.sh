#!/bin/bash
set -euo pipefail

usage() {
  cat <<'EOF'
Usage: ./scripts/test-firmware.sh [--skip-arduino] [--require-arduino] [--help]

Run the host C++17 firmware simulation suite and Python telemetry
decoder/transcript/PTY tests, then compile both ESP32 sketch variants
(UAMC_ENABLE_LEGACY_PWM=0 and UAMC_ENABLE_LEGACY_PWM=1) when arduino-cli
is available.

Options:
  --skip-arduino     Run host tests only; skip arduino-cli compilation.
  --require-arduino  Fail if arduino-cli cannot be found.
  -h, --help         Show this help text and exit.

Environment:
  ARDUINO_CLI        Optional explicit path to the arduino-cli binary.
EOF
}

skip_arduino=0
require_arduino=0

while (( $# > 0 )); do
  case "$1" in
    --skip-arduino)
      skip_arduino=1
      shift
      ;;
    --require-arduino)
      require_arduino=1
      shift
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

if (( skip_arduino && require_arduino )); then
  echo 'Cannot combine --skip-arduino and --require-arduino.' >&2
  exit 2
fi

repo_root=$(CDPATH='' cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd)
firmware_dir="$repo_root/ros2_ws/src/uamc_firmware"

echo '==> Running host firmware C++17 + Python decoder/transcript/PTY tests'
"$firmware_dir/test/run_tests.sh"

if (( skip_arduino )); then
  echo '==> Skipping ESP32 arduino-cli compilation (--skip-arduino).'
  exit 0
fi

arduino_cli=''
if [[ -n "${ARDUINO_CLI:-}" ]]; then
  if [[ -x "$ARDUINO_CLI" ]]; then
    arduino_cli="$ARDUINO_CLI"
  elif command -v "$ARDUINO_CLI" >/dev/null 2>&1; then
    arduino_cli=$(command -v "$ARDUINO_CLI")
  else
    echo "ARDUINO_CLI is set to '$ARDUINO_CLI' but is not executable." >&2
    exit 1
  fi
elif command -v arduino-cli >/dev/null 2>&1; then
  arduino_cli=$(command -v arduino-cli)
elif [[ -x /tmp/uamc-arduino-toolchain/bin/arduino-cli ]]; then
  arduino_cli=/tmp/uamc-arduino-toolchain/bin/arduino-cli
  export ARDUINO_DIRECTORIES_DATA="${ARDUINO_DIRECTORIES_DATA:-/tmp/uamc-arduino-toolchain/data}"
  export ARDUINO_DIRECTORIES_DOWNLOADS="${ARDUINO_DIRECTORIES_DOWNLOADS:-/tmp/uamc-arduino-toolchain/downloads}"
  export ARDUINO_DIRECTORIES_USER="${ARDUINO_DIRECTORIES_USER:-/tmp/uamc-arduino-toolchain/user}"
fi

if [[ -z "$arduino_cli" ]]; then
  if (( require_arduino )); then
    echo 'ERROR: arduino-cli not found (checked $ARDUINO_CLI, PATH, and /tmp/uamc-arduino-toolchain/bin/arduino-cli).' >&2
    exit 1
  fi
  echo 'WARNING: arduino-cli not found; skipping ESP32 sketch compilation.' >&2
  exit 0
fi

build_dir=$(mktemp -d "${TMPDIR:-/tmp}/uamc-arduino-build.XXXXXXXX")
trap 'rm -rf "$build_dir"' EXIT

sketch_dir="$firmware_dir/dinoco_esp32"
echo "==> Compiling ESP32 sketch using $arduino_cli"
for variant in 0 1; do
  echo "--- Variant UAMC_ENABLE_LEGACY_PWM=$variant (esp32:esp32:esp32)"
  "$arduino_cli" compile \
    --fqbn esp32:esp32:esp32 \
    --build-path "$build_dir/pwm_${variant}" \
    --build-property "compiler.cpp.extra_flags=-DUAMC_ENABLE_LEGACY_PWM=${variant}" \
    "$sketch_dir"
done

echo '==> Firmware host tests and both ESP32 builds passed.'
