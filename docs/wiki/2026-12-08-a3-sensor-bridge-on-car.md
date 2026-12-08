# A3 sensor bridge on the car

2026-12-08 (Pi clock 2026-12-09 01:28 IST) · Branch `A3` at `c6089b5` · Ticket
**T4** of the [A3 plan](../development/plans/2026-12-08-a3-sensor-bridge.md).
Decisions and review history:
[A3 decisions](2026-12-08-a3-sensor-bridge-decisions.md).

## Setup

- **Pi:** a clone of `jellotheman/uamc-dinoco-car` on `A3` at
  `~/uamc-dinoco-car`, updated by `git pull` after pushes from WSL.
- **Container:** `uamc-jazzy`, created from `ros:jazzy-ros-base`, running as
  uid 1000 with the dialout group. The ESP32 and RPLIDAR C1 are passed in by
  their `/dev/serial/by-id` paths.
- **Dependencies:** rosdep installed about 380 packages in about 6 minutes,
  including `ros-jazzy-diagnostic-updater`.
- **Build:** `colcon build --symlink-install` built 10 packages, including
  `rplidar_ros` at `24cc9b6`, in 5 min 20 s with no errors.
- **Car state:** on the floor, drive power isolated, sensors-only ESP32
  firmware.
- **Box test objects:**
  - a wash bag 30 cm ahead of the front bumper, the operator's measurement;
  - a large bucket 30 cm to the left of the left wheel's outer face;
  - other room clutter around the car.

`ros2 launch uamc_bringup physical_sensors.launch.py` ran in ROS domain 78
and wrote session `20261208T195838Z-8ea3608a`. A 20 s probe subscribed to
every output. The probe is a supervisor scratch script and isn't committed.

## Results

| Check | Result |
| --- | --- |
| `/imu/data_raw` | **50.00 Hz**. Stamps strictly increasing, intervals 17.7–21.4 ms. Receipt − stamp: 4.3 / 8.0 / 10.1 ms (min / median / max). Frame `imu_link`, `orientation_covariance[0]` = −1. At rest, accel (−0.33, −0.87, 9.50) m/s² in sensor axes; gyro rounds to 0 at the 1/900 rad/s resolution. |
| `/wheel/twist` | **100.00 Hz**. Stamps strictly increasing, intervals 6.0–12.0 ms. Receipt − stamp: 0.3 / 0.7 / 5.5 ms. Frame `base_link`. vx exactly 0 at rest. |
| `/scan` | **10.01 Hz**. 720 rays, `angle_increment` **0.00871 rad**, `scan_time` 0.0998 s, range 0.15–16 m, frame `laser_link`. Receipt − stamp: 97 / 100 / 103 ms. |
| `/tf_static` | `base_link → imu_link` (0.150, 0, 0.083), yaw −π/2. `base_link → laser_link` (0.210, 0, 0.133), yaw π. Matches the profile. |
| `/diagnostics` | `scan_watchdog`, `imu`, `wheel` and `link` statuses all OK. The clock mapper was ready. One CRC reject from the partial first line. Firmware `unknown`, because opening the port didn't reset the ESP32, so no banner arrived. |

## Box test

Here are the nearest returns under 1 m, by bearing from the LiDAR in
`base_link` (0° is forward, +90° is left):

- **Straight ahead (−10° to +10°):** a solid return 0.39–0.41 m from the
  LiDAR, at `base_link` (+0.61 to +0.62, ≈0). This is the wash bag.
- **Left (+70° to +100°):** a solid return 0.34–0.37 m from the LiDAR, at
  `base_link` (+0.14 to +0.33, +0.34 to +0.38). This is the bucket. Its
  expected face is at y ≈ 0.40 m (wheel outer face ≈ 0.10 m plus 0.30 m).
- **Other directions:** scattered returns behind and to the right, at
  0.4–0.9 m, are room clutter.

**Result:** on 2026-12-08 the provisional `laser_link` yaw **π** was
confirmed. Forward is forward, and the left-hand object appears at +y, so the
scan isn't mirrored. Range agreement is only rough. The operator estimated
the bag as about 30 cm from the LiDAR, and the scan measured 0.39–0.41 m from
the rotation centre. The LiDAR's x offset (an estimate) and the car's outline
are measured properly in **U3**.

## Findings

- **Stopping-check resolution risk cleared.** The C1 with `angle_compensate`
  publishes 720 rays at 0.0087 rad, under `uamc_assessment`'s 0.01 rad limit.
  This supersedes the risk recorded on the decisions page.
- **LiDAR stamps mark scan start.** `rplidar_ros` stamps the scan when the
  fetch begins, and the fetch waits a whole rotation (`scan_time` 0.0998 s).
  So `header.stamp` falls close to the start of the rotation, which matches
  the `LaserScan` convention of first-ray time. The ~100 ms receipt delay is
  the rotation itself. This wasn't checked against an independent time
  source.
- **IMU and wheel stamps lead receipt by under about 10 ms.** They are mapped
  ESP32 sample times, as designed.
- **Bug found:** diagnostics reported `imu_missing_frames` 271,741 and
  `wheel_missing_frames` 543,481, about the ESP32's whole sequence since boot
  (50 and 100 frames per second over about 90 minutes). So right after
  opening the port, the bridge accepted a frame with a sequence near 0, or an
  old buffered frame, before the live data. The first-frame explanation was
  ruled out: the counting code already starts each link fresh, and a
  regression test confirms it (`bce8448`). A later passive `capture.py` read
  saw clean frames, so the fault is intermittent. Bytes left in the
  USB-serial chip from an earlier session are the likely cause, but this
  isn't proven. Such a burst could also publish old samples with fresh
  stamps. The guard follows in a separate commit: flush input and drop a
  settle window at link-up, and treat a jump in the ESP32 clock of more than
  1 s as a resync.
- **Shutdown:** `rplidar_node` took more than 5 s to stop after SIGINT. The
  launch escalated to SIGTERM and it exited cleanly. All processes stopped.

## Confirmation run after the guard (`a2c56f8`)

On 2026-12-08, after a pull and rebuild on the Pi, a second 15 s run
measured:

- **Rates:** IMU 50.00 Hz, wheel 100.01 Hz and scan 10.01 Hz. Stamp lags
  matched the first run.
- **Counters:** `imu_sequence_gaps`, `wheel_sequence_gaps`,
  `*_missing_frames`, `crc_rejects` and `resyncs` were all **0**. The
  settle window dropped 31 lines at link-up.
- **Wheel speed at rest:** ±0.0024 m/s. This is a single count over one of
  the shortest (6 ms) intervals: 1.4551e-5 m ÷ 0.006 s. Nobody touched the
  car.

The stale-start fault didn't recur, but this one clean run doesn't prove
the guard fixed it, because the fault was intermittent.

## Open

- A4 owns the EKF, the IMU tilt and scale, and the curved run that decides
  which differential shaft the encoder reads.
- The combined serial owner for sensors and drive commands waits for
  A6-phys.
- The LiDAR stamp error hasn't been measured against an independent clock.
