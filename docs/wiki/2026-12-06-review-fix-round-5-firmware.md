# Review fix round 5 on 2026-12-06

On 2026-12-06, the Chief of Staff worker, read-only reviewer, and supervisor
verified the
[Firmware round](../development/plans/2026-12-05-thermo-nuclear-review-fixes.md#round-5--firmware--finding-5-small--medium),
covering
[firmware bus-retry recovery, decoder baseline safety, and repeatable host tests (finding 5)](../development/reviews/2026-12-05-v2-thermo-nuclear-review.md#5-medium--the-firmware-cannot-retry-bus-setup-after-a-startup-failure).
The base was `be4e043` (handoff checkpoint atop `eee6136`) on `v2`. At
acceptance, Round 5 was unstaged.

## Decisions

- **Decoder baseline safety (`ros2_ws/src/uamc_firmware/capture.py`):**
  `Decoder.decode()` now clears `self.previous_wheel = None` on any
  `ValueError` (invalid CRC, non-ASCII payload, invalid header, invalid IMU
  or wheel fields, or consecutive-angle delta disagreement) without relying
  on `capture()` to reset it. `Decoder._wheel()` updates `previous_wheel`
  only after all validation checks pass.
- **Bounded bus retry, sensor models, and main-loop serial ownership
  (`ros2_ws/src/uamc_firmware/dinoco_esp32/`):** Replaced the one-shot
  `bool bus_ready` with `dinoco::BusState` (`bus_state.h`), which performs
  at most one bounded `Wire.begin(kSdaPin, kSclPin, 100000)` attempt per
  500 ms interval with `checkWatchdog()` before and after. Extracted
  `dinoco::WheelSensor` (`wheel_sensor.h`, with explicit `has_baseline_`
  tracking) and `dinoco::ImuSensor` (`imu_sensor.h`, bounded one-step-per-loop
  configuration and fault recovery) so both return typed `WheelSample` /
  `ImuSample` structs (`telemetry.h`). `dinoco::DinocoController`
  (`dinoco_controller.h`) owns frame formatting, CRC-16/CCITT-FALSE, and
  non-blocking serial writes, leaving `dinoco_esp32.ino` as a thin Arduino
  wrapper.
- **Preserved contracts and repeatable host harness
  (`ros2_ws/src/uamc_firmware/test/`):** Kept both clocks (`esp32_us` and
  `pi_receipt_monotonic_ns`), CRC-16/CCITT-FALSE, 32-bit sequence counters,
  non-blocking TX drops, actuator output disabled by default
  (`UAMC_ENABLE_LEGACY_PWM=0`), and the opt-in legacy bench variant
  (`UAMC_ENABLE_LEGACY_PWM=1`). Added simulated I2C, bounded UART, monotonic
  clock, and `Servo` mocks (`sim_platform.hpp`, `test_firmware.cpp`,
  `test_capture.py`, `run_tests.sh`) that emit real wire transcripts from
  the C++17 firmware tests directly into `capture.py` tests. Updated
  [uamc_firmware/README.md](../../ros2_ws/src/uamc_firmware/README.md#host-tests)
  with the host test commands.

## Evidence

- **Host firmware and decoder suite (`./ros2_ws/src/uamc_firmware/test/run_tests.sh`):**
  Compiled and passed `test_firmware.cpp` with `-std=c++17 -Wall -Wextra -Werror`
  for both `UAMC_ENABLE_LEGACY_PWM=0` and `UAMC_ENABLE_LEGACY_PWM=1`, plus
  **16 Python unit, end-to-end transcript, and Linux PTY tests** in 0.19 s.
  Exercised bus startup failure and 500 ms recovery, bounded IMU configuration
  and fault recovery, invalid input (corrupt I2C, magnet faults, half-turn
  ambiguity, bad CRC/headers/fields, malformed/overlong PWM lines), clock
  resets, missed samples (UART TX full drops), forward and reverse encoder
  wraparound, and `LegacyPwm` startup neutral and 300 ms watchdog expiry.
- **ESP32 `arduino-cli` builds (`esp32:esp32` `3.3.7`, `Adafruit BusIO`
  `1.17.4`, `ESP32Servo` `3.0.7`):**
  - Default (`UAMC_ENABLE_LEGACY_PWM=0`): passed (310,612 B flash / 23,692 B RAM).
  - Legacy PWM bench (`UAMC_ENABLE_LEGACY_PWM=1`): passed (333,543 B flash /
    24,208 B RAM).
- **Independent ROS Jazzy check (`./scripts/verify-jazzy.sh`):** All nine
  ROS packages built; **249 Colcon test entries, zero errors, failures, or
  skips**.
- **Archived scorer regression (`scorer_regression compare`):** All **13
  archived cases** (12 Basic, 1 Qualification) passed and matched the
  retained baseline (`83c4e60`).
- **Independent read-only review (`reviewer`, `google/gemini-4-hydrogen:medium`):**
  Verdict **PASS** with no defects found.

## Remaining gaps

- Physical ESP32 board identification, flashing, BNO055/AS5600 wiring and
  I2C clock-stretching behavior, mounted encoder calibration, live USB
  timing, and restrained bench PWM neutral/cutoff checks remain physical
  vehicle tests and were not performed.
- Round 6 (Run control B, finding 7) was not started.
