# A3 sensor bridge decisions

2026-12-08 · `v2` at `521bf60` · Task **A3** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A3 sensor bridge plan](../development/plans/2026-12-08-a3-sensor-bridge.md).
This page is the Chief of Staff record for A3. Later findings are added as
new dated entries. Earlier entries are marked superseded, not rewritten.

## Decisions on 2026-12-08

**One serial owner, sensors-only firmware.** The ESP32 has one USB serial
link. As of `521bf60`, the A2 actuator adapter locks the port exclusively and
requires the legacy-PWM firmware, while the flashed firmware is the
sensors-only build. The user chose (the recommended option) to have the A3
bridge own the port with sensors-only firmware. Merging sensor telemetry and
drive commands into one serial owner is deferred to A6-phys, after the U4
restrained bench test. Reason: A3 work stays physically unable to drive the
car, and A2's reviewed adapter isn't reopened before it can be bench-tested.

**Standalone physical sensors launch.** As of `521bf60`, `practice.launch.py`
only knows simulation, and its profile schema rejects unknown keys, so there
is nowhere to keep physical mounts. The user chose (the recommended option)
a new physical sensors launch with its own strict vehicle profile,
snapshotted into the session folder before any child starts, so the Round 4
rule [snapshot over launch arguments](2026-12-06-review-fix-round-4-launch.md)
still holds. A physical mode in `practice.launch.py` waits for A6-phys.
Reason: it avoids changing every session consumer (monitor, viewer, replay,
scorers) before the car can drive.

**Agent defaults, not contested by the user:**

- IMU goes out as `sensor_msgs/Imu` on `/imu/data_raw`. Wheel speed goes
  out as `TwistWithCovarianceStamped` on `/wheel/twist` for A4, plus a raw
  encoder topic.
- ESP32 time is mapped to ROS time using the lower envelope of the receipt
  offset.
- No `/feedback/motion` until a physical standstill source is qualified.
- Code goes in `uamc_bringup`, reusing A2's CRC, serial port and PTY test
  helper.

## LiDAR facts gathered on 2026-12-08

From the driver research, with sources in the session's notes and not yet
checked on hardware:

- The Jazzy apt package `ros-jazzy-rplidar-ros` 2.1.0 doesn't support the
  RPLIDAR C1. C1 support is on the `ros2` branch from commit `70d9185`. The
  plan pins `24cc9b6` in a `.repos` file.
- The C1 is a 360° scanner. The driver turns angles with `π − angle`, so
  the device's datasheet "front" can come out along −x of the scan frame.
  The mount yaw (0 or 180°) is set by a box test with the user in ticket T4.
- `header.stamp` is host time taken before the driver fetches each scan, not
  device acquisition time. The error can approach one scan period (about
  100 ms). T4 measures it.
- After an unplug at runtime the driver stops publishing without exiting.
  The launch adds a stale-scan diagnostic.
- **Risk for A5/A6-phys:** `uamc_assessment` accepts scans with
  `angle_increment` up to 0.01 rad. A C1 at about 5 kHz and 10 Hz with
  angle compensation may publish 1° (0.0175 rad) bins, which the stopping
  check would reject. T4 records the real value. Changing the limit is a
  separate decision.

## Hardware on 2026-12-08

The Pi (`dinoco`) showed the ESP32 at
`usb-1a86_USB_Single_Serial_5B15011164-if00` (`/dev/ttyACM0`), the LiDAR's
CP2102N at
`usb-Silicon_Labs_CP2102N_USB_to_UART_Bridge_Controller_7650a6319731f1119a5c875f30d20014-if00-port0`
(`/dev/ttyUSB0`), and a Lenovo FHD webcam. The `ros:jazzy-ros-base` image
was present, with no running container.

## T1 decoder on 2026-12-08 (`9a6b15f`)

- As of `9a6b15f`, the C++ `TelemetryDecoder` follows `capture.py`'s rules,
  checked against a committed transcript and expected output generated from
  `capture.py`. The `esp32_us` field is the firmware's 64-bit microsecond
  clock and doesn't wrap; only the sequence counters wrap at 2³². This
  corrects the earlier plan wording that assumed a 32-bit clock wrap.
- The C++ integer parser is stricter than Python's `int()`. It rejects
  whitespace and underscores, which the firmware never sends.
- `ClockMapper` takes the minimum receipt offset over a 5 s sliding window.
  It resets after more than 1 s of silence or when the ESP32 clock goes
  backwards. The bridge resets it on a boot banner.
- Friction: the implementer staged the user's unrelated `.gitignore` edit
  into the T1 commit. The supervisor removed it from the commit, and the
  user then had it committed separately as `0e99b12`. Later implementer
  briefs say to stage files by explicit path only.

## T2 bridge node on 2026-12-08 (`95c8056`)

- As of `95c8056`, `sensor_bridge` publishes `/imu/data_raw`,
  `/wheel/twist`, `/wheel/encoder` (new `uamc_interfaces/WheelEncoder`) and a
  1 Hz `/diagnostics` status. It doesn't publish `/feedback/motion`.
- Wheel speed sigma is 0.01 m/s + 3 % of |v|. No wheel noise was measured in
  motion, so the relative term is an implementer default that covers the
  0.76 % calibration spread with margin. A4 should revisit it.
- A legacy-PWM or PWM-fault banner switches all output off until a sensors
  banner arrives, even across port reconnects.
- The full `test-ros.sh` run reported one failure outside A3:
  `mission_authority_contract_test::test_sensor_freeze_during_bypass_causes_safe_fault`.
  It passed twice when run alone. It's unconfirmed whether the test is
  flaky on `v2`. The review stage reruns the full gate.
- Friction: colcon can't build `uamc_bringup` on its own without its exec
  dependencies, so the implementer iterated with plain cmake.

## Review fixes on 2026-12-08 (after `248adae`)

Two Opus reviews (standards and spec) of T1 to T3 led to these changes. The
commit ids are in the branch log.

- Freshness and rates key off published samples, not accepted frames. A stream
  of `valid=0` IMU frames is now stale. Wheel frames dropped while the clock
  isn't ready no longer count as fresh.
- Samples whose ROS stamp can't be formed (ROS time 0 under `use_sim_time`, or a
  stamp before the epoch) are skipped and counted as `unstamped_samples`. The
  stamp is never clamped. The reader thread also catches every exception, so
  the node can't `std::terminate`.
- The physical profile is the single source of every bridge setting. The new
  `wheel.speed_sigma_mps`, `wheel.speed_relative_sigma` and `bridge.*` fields
  are marked CHOSEN in their provenance. The node has no defaults for them (only
  the two frame ids have), and `wheel_counts_per_turn` is gone (the constant
  4096). A launch test compares the passed parameters with the node's
  declared set.
- `/diagnostics` now comes from `diagnostic_updater` (`sensor_bridge: link`,
  `sensor_bridge: imu topic status`, `sensor_bridge: wheel topic status`,
  `scan_watchdog: scan topic status`). Rates come from `FrequencyStatus` with a
  floor of `1 / stale timeout`, so one stale stream is now ERROR, not WARN, and
  the `imu_rate_hz`/`wheel_rate_hz` keys are replaced by the standard
  `FrequencyStatus` keys. Receipt-age keys are named `<stream>_receipt_age_s`
  (host steady-clock receipt, not source age).
- `WheelEncoder.msg` (unreleased): `state` is a `uint8` with `STATE_*`
  constants, every optional value has a `*_valid` flag and `sequence_gaps` is
  gone (it stays in diagnostics).
- `ClockMapper` needs 10 observations before it is ready, so the first stamps
  are not one sample's full USB latency.
- Launch: the `ros_domain_id` argument is removed (the environment is the only
  source, validated like `practice.launch.py`); `scan_watchdog` starts only when
  the LiDAR is enabled.
- Tests: `PtyPair` is shared in `test/pty_pair.hpp`; the mid-stream banner tests
  (node and core) no longer use a backwards clock, so they prove the banner
  itself re-baselines. The catch-all in the reader thread has no direct test
  because no code path throws there any more.

## Code review on 2026-12-08 (`248adae` → `60f8b0d`)

Two Opus reviewers ran the `code-review` skill against `v2..A3` at
`248adae`, one on coding standards and one on the plan. The reports are
supervisor notes and aren't committed. A Sonnet implementer fixed every
accepted finding in `60f8b0d`. `./scripts/test-ros.sh` then passed with
**503 tests and 0 failures**.

- **Bugs fixed:**
  - IMU and wheel freshness now keys off published samples, so a run of
    invalid IMU frames reads as stale.
  - A sample with no valid ROS stamp (sim time before `/clock`) is skipped
    and counted rather than crashing the reader thread.
  - Every bridge setting now comes from the session snapshot.
  - Calibration values are required parameters, so the profile is their
    only source.
- **Standard applied:** health reporting moved to the maintained
  `diagnostic_updater` (AGENTS.md "Prefer maintained packages").
  - Statuses: `sensor_bridge: link`, `sensor_bridge: imu topic status`,
    `sensor_bridge: wheel topic status` and
    `scan_watchdog: scan topic status`.
  - A single stale stream now reads ERROR.
  - The Pi container needs `ros-jazzy-diagnostic-updater`, which rosdep
    installs.
- **Cleanups:**
  - `WheelEncoder.msg` uses `uint8` state constants and one `*_valid`
    flag per field. `sequence_gaps` moved to diagnostics.
  - The `ros_domain_id` launch argument was removed; the domain comes from
    the environment, as in the live launches.
  - The watchdog starts only when the LiDAR is enabled.
  - The PTY test helper is shared between the A2 and A3 tests.
  - The banner test now proves the banner itself re-baselines.
  - `ClockMapper` needs 10 observations before it's ready.
- **Left open:**
  - The parity transcript is hand-written and checked against
    `capture.py`, not produced by the firmware emitter.
  - The TF test checks the generated URDF, not live `/tf_static`. T4
    checks that on the car.
  - The reader-thread exception catch has no direct test.
  - `./scripts/test-replay.sh` wasn't run, because A3 doesn't change
    replay.

## On-car results on 2026-12-08 (`c6089b5`)

See [A3 sensor bridge on the car](2026-12-08-a3-sensor-bridge-on-car.md).
- The box test confirmed the `laser_link` yaw π recorded above as
  provisional. On 2026-12-08 it is verified.
- The "Risk for A5/A6-phys" angle-increment entry above is **superseded**.
  The C1 publishes 720 rays at 0.0087 rad, under the 0.01 rad limit.
- The IMU position (0.150, 0, 0.083) m was measured by hand by the team in
  `c6089b5`. It's rough, about ±2.5 cm in z.
