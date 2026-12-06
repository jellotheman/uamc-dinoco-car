# Testing and verification

Run only the checks that match what you changed. All commands run from the
repository root.

## What did I change? → What to run

| What you changed | Run |
| --- | --- |
| ROS C++/Python code, nodes, `.msg`/`.srv`/`.action`, or launch assembly | `./scripts/test-ros.sh` |
| Driving, mission, authority, perception, tracking, sim, or live launch | `./scripts/test-ros.sh` then `./scripts/test-sim.sh quick` (`basic`, `qual`, or `all` for broader changes) |
| Replay, recording, archive decoding, or operator playback | `./scripts/test-ros.sh` then `./scripts/test-replay.sh` |
| Firmware (`ros2_ws/src/uamc_firmware/`) | `./scripts/test-firmware.sh` |
| Offline scorers (`score_basic`, `score_practice`) or archived `.msg` schemas | `./scripts/test-ros.sh` then `./scripts/test-scorer-compat.sh` |
| Physical vehicle, wiring, calibration, or bench hardware | Manual gates only ([evidence by environment](../design/verification-validation.md#evidence-by-environment)) |

Passing any of the automated scripts above does **not** establish physical
vehicle readiness. Keep physical actuation disabled until the commissioning
gates are verified on the vehicle.

---

## `./scripts/test-ros.sh` (alias `./scripts/verify-jazzy.sh`)

Clean ROS 2 Jazzy build of all 9 ROS packages and full execution of every
registered `gtest` and `pytest` suite in an isolated environment (ignoring
sourced overlays and local colcon defaults). `./scripts/verify-jazzy.sh`
delegates directly to `test-ros.sh` for CI compatibility.

- **Options:** `--help`
- **What it proves:** Everything compiles cleanly under ROS 2 Jazzy and all
  registered unit, geometry, archive-decoding, launch-assembly, and lock-logic
  tests pass.
- **What it cannot prove:** Live Gazebo simulation, real sensor rendering,
  DDS motion/clock behavior, vehicle trajectory scoring, or ESP32 firmware.
- **Where to inspect failures:** The script prints `Verification output: <dir>`
  (under `${TMPDIR:-/tmp}/uamc-jazzy.XXXXXXXX`) and keeps it for inspection:
  - Full test summary: `<dir>/log/test-result.txt`
  - Per-package build/test logs: `<dir>/log/build_*/` and `<dir>/log/test_*/`

## `./scripts/test-sim.sh`

Runs live headless Gazebo simulation smoke probes sequentially and immediately
scores each fresh recording against ground truth (`score_practice` for
Qualification, `score_basic` for Basic Heat). Prints a per-case `PASS`/`FAIL`
summary table and exits non-zero if any case fails.

```bash
./scripts/test-sim.sh [quick|basic|qual|all] [--install-base DIR] [--domain ID] [--evidence-dir DIR]
```

- **Modes:**
  - `quick` (default): Qualification `nominal` + Basic `nominal`
  - `basic`: All 6 Basic Heat cases (`nominal`, `uncertain`, `withheld`,
    `prohibited`, `blocked`, `stale`)
  - `qual`: Qualification `nominal`, `operator_stop`, `adjacent`, `input_loss`
  - `all`: `qual` + `basic`
- **Options:**
  - `--install-base DIR`: Reuse a prebuilt colcon install directory (for
    example `<jazzy-run-dir>/install`) instead of building a clean temp workspace.
  - `--domain ID`: Localhost `ROS_DOMAIN_ID` (`0..232`, never `97`). By default,
    picks an unused domain starting at `108` with `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`.
  - `--evidence-dir DIR`: Keep outputs in a chosen directory instead of
    `${TMPDIR:-/tmp}/uamc-sim.XXXXXXXX`.
- **What it proves:** End-to-end live launch, Gazebo sensor rendering, driving,
  mission/authority state transitions, fault/stop handling, recording capture,
  and independent ground-truth trajectory/geometry scoring on fresh runs.
- **What it cannot prove:** Isolated replay behavior, ESP32 hardware/wiring, or
  physical vehicle dynamics and stopping distance.
- **Where to inspect failures:** Under `<evidence-dir>/<qual|basic>/<case>/`:
  - `launch.log`: ROS launch, node, and Gazebo output
  - `check.json`: Live probe trace and checks (plus `probe-error.log` on Basic failure)
  - `score.json`: Ground-truth scorer output (`geometry_pass` or `pass`)
  - `<timestamp>-<id>/`: Full saved bag and `session.json`

## `./scripts/test-replay.sh`

Verifies read-only isolated replay on domain `97` alongside a separate disarmed
live Gazebo graph (`--live`), checking clock isolation, historical topic
playback, lane recomputation, and absence of live authority leaks.

```bash
./scripts/test-replay.sh [--record PATH] [--install-base DIR] [--domain ID] [--evidence-dir DIR]
```

- **Options:**
  - `--record PATH`: Closed session directory containing `session.json` and
    `bag/`. If omitted, first runs `practice_smoke.py nominal` to generate a
    fresh closed recording.
  - `--install-base DIR`: Reuse a prebuilt colcon install directory instead of
    building a clean temp workspace.
  - `--domain ID`: Unused localhost `ROS_DOMAIN_ID` for the `--live` Gazebo
    graph (never `97`; default auto-selected starting at `108`).
  - `--evidence-dir DIR`: Output directory (default
    `${TMPDIR:-/tmp}/uamc-replay.XXXXXXXX`).
- **What it proves:** Isolated domain-`97` playback, single replay `/clock`,
  recomputed lane output, and domain isolation from a concurrent disarmed live
  Gazebo session.
- **What it cannot prove:** Live closed-loop driving changes, operator Qt GUI
  interactions, or interactive seek/restart.
- **Where to inspect failures:** Under `<evidence-dir>/replay/`:
  - `replay.log`: Isolated replay launch log
  - `live.log`: Concurrent disarmed Gazebo graph log
  - `check.json`: Observed clock publishers, sample counts, recomputed lanes,
    and live isolation counts

## `./scripts/test-firmware.sh`

Runs the host C++17 firmware simulation tests (both `UAMC_ENABLE_LEGACY_PWM=0`
and `UAMC_ENABLE_LEGACY_PWM=1`) and Python decoder/transcript/PTY tests via
`ros2_ws/src/uamc_firmware/test/run_tests.sh`, then compiles both ESP32 sketch
variants for `esp32:esp32:esp32` when `arduino-cli` is available.

```bash
./scripts/test-firmware.sh [--skip-arduino] [--require-arduino]
```

- **Options:**
  - `--skip-arduino`: Run host C++17 + Python tests only; skip `arduino-cli`.
  - `--require-arduino`: Fail instead of warning if `arduino-cli` is not found
    (checks `$ARDUINO_CLI`, `PATH`, and `/tmp/uamc-arduino-toolchain/bin/arduino-cli`).
- **What it proves:** Firmware state machine, CRC-16/CCITT-FALSE framing,
  decoder baseline safety, watchdog/I2C retry logic under mocks, and clean
  ESP32 Arduino compilation for both build variants.
- **What it cannot prove:** Physical I2C clock-stretching, real BNO055/AS5600
  wiring/magnet alignment, USB serial latency on the Pi, or restrained bench PWM
  behavior (see [the firmware README](../../ros2_ws/src/uamc_firmware/README.md)).

## `./scripts/test-scorer-compat.sh`

Narrow compatibility wrapper around `scorer_regression compare` for the frozen
13-recording S6/S7 archive matrix. **Use ONLY when changing offline scorers
(`score_basic`, `score_practice`) or archived `.msg` schemas.**

```bash
./scripts/test-scorer-compat.sh --archive-root /path/to/increment-02-evidence --baseline /path/to/checkpoint.json [--install-base DIR]
```

- **Options & env:** `--archive-root` (or `UAMC_ARCHIVE_ROOT`), `--baseline`
  (or `UAMC_SCORER_BASELINE`), `--install-base DIR`.
- **What it proves:** Offline scorer reports and `.msg` bag decoding remain
  byte/value-compatible with the baseline across the retained S6/S7 bags.
- **What it cannot prove:** Live runtime driving code (`uamc_mission`,
  `uamc_authority`, `uamc_perception`, `uamc_tracking`, `uamc_sim`,
  `uamc_operator`) — archived bags never execute live nodes.
- **How to capture a baseline:** See the
  [archived scorer regression guide](../archive/scorer-regression.md).

## Physical vehicle and bench commissioning

Automated scripts cannot test wiring, sensor mounting, battery protection,
emergency cutoff, steering/ESC calibration, or real traction and braking.
Follow [Verification and validation — evidence by environment](../design/verification-validation.md#evidence-by-environment)
for output-disabled sensor capture, restrained bench checks, and commissioned
physical trials.
