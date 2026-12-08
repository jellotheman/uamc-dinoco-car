# A3 Pi sensor bridge plan

2026-12-08. Implementation plan for task **A3** of the
[pre-Increment 3 plan](2026-12-06-pre-increment-03-physical-navigation.md),
based on `v2` at `521bf60`. Integration branch: `A3`. Decisions and their
reasons are recorded in the
[A3 decisions wiki page](../../wiki/2026-12-08-a3-sensor-bridge-decisions.md).
Orchestrated with the `chief-of-staff` skill: one implementer subagent per
ticket, run one after another.

## Problem

A4 (the wheel-plus-IMU EKF) and A5 (the local costmap) need the car's real
sensors as ROS topics with acquisition-time stamps and a known pose on the
car. Today the IMU and wheel encoder only reach the Pi as serial text read by
`capture.py`, the LiDAR has no ROS driver installed on the Pi, and the only
TF tree describes the simulated car.

## Solution

- A ROS-free C++ **telemetry decoder** parses `I1`/`W1` frames with the same
  rules as `capture.py` and maps ESP32 sample time to ROS time.
- A thin **sensor bridge node** in `uamc_bringup` owns the ESP32 serial port
  and publishes IMU, wheel velocity and raw encoder topics.
- A strict **physical vehicle profile** holds the sensor mounts and wheel
  constants with provenance. A new **physical sensors launch** snapshots it
  into the session folder before starting anything (Round 4 precedence),
  then starts the bridge, the LiDAR driver and the `/tf_static` publisher.
- The LiDAR uses the maintained `rplidar_ros` driver, pinned to a `ros2`
  branch commit with RPLIDAR C1 support. Only the Pi workspace imports it.

## User stories

1. As the A4 author, I want `sensor_msgs/Imu` in `imu_link` with measured
   noise covariances and no fake orientation, so that robot_localization can
   fuse yaw rate.
2. As the A4 author, I want forward wheel speed as
   `geometry_msgs/TwistWithCovarianceStamped` in `base_link`, so that the EKF
   takes it without a custom adapter.
3. As an operator debugging the encoder, I want raw counts, state, magnet
   status and sequence gaps on a topic, so that I can see why wheel speed
   went missing.
4. As any consumer, I want stamps that mean "when the sensor sampled", so
   that time alignment and staleness checks are honest.
5. As any consumer, I want missing or invalid samples to be absent rather
   than zeros, so that no node mistakes a dropout for standstill.
6. As the costmap and stopping-check author, I want `/scan` from the real
   LiDAR in a frame that exists on `/tf_static`, so that the existing
   `base_link` lookups work unchanged.
7. As the team, I want the mounts and constants to come from one reviewed
   file recorded with each session, so that a run can't silently use
   different geometry from what was measured.
8. As the operator at the car, I want one launch command that starts all
   physical sensors without enabling any actuation.
9. As a reviewer, I want the bridge tested offline against serial
   transcripts, including CRC errors, resets and gaps, so that
   `./scripts/test-ros.sh` catches regressions without the car.

## Implementation decisions

- **Serial ownership.** The bridge is the only process on the ESP32 port and
  expects the sensors-only firmware banner `READY,UAMC,1,SENSORS`. It
  refuses to start beside the A2 actuator adapter (the port lock already
  enforces this). Combining sensor telemetry and drive commands in one
  serial owner is deferred to A6-phys after the U4 bench test.
- **Reuse.** Use A2's CRC function, `PosixSerialPort` and test PTY helper.
  Add a new I1/W1 field parser beside the existing line classifier.
- **Decoder parity.** Match `capture.py`: CRC first, strict field counts,
  sequence and clock checks. Wheel rate comes only from state `V` frames with
  consecutive sequence numbers and an interval over 0 and up to 30 ms. A
  boot banner clears all baselines.
- **Clock mapping.** Mapped stamp = ESP32 sample time + offset. The offset
  is the lower envelope of (host receipt time − ESP32 time) over a sliding
  window, so USB latency jitter doesn't move stamps. Reset on a banner, an
  ESP32 clock going backwards, or a long silence. Publish nothing until the
  first offset estimate is ready.
- **Topics.**
  - `/imu/data_raw`: `sensor_msgs/Imu` in `imu_link`. Orientation
    covariance[0] = −1. Angular velocity and linear acceleration
    covariances come from the measured noise in the commissioning wiki.
  - `/wheel/twist`: `TwistWithCovarianceStamped` in `base_link` with
    vx = forward sign × counts × m-per-count ÷ dt. Other axes are unused
    and get large variances.
  - `/wheel/encoder`: a new `uamc_interfaces` message with raw counts,
    delta, state, magnet status, sequence and gap count.
  - Sensor-data QoS on all of them.
- **No `/feedback/motion`.** The bridge doesn't publish `MotionFeedback`
  until a physical standstill source is qualified (IF-FEEDBACK).
- **Profile.** A new strict physical vehicle YAML, using the A2 calibration
  loader's strict-YAML rules with required provenance strings, holds:
  - mounts: `imu_link` as measured rotation yaw −π/2, roll and pitch 0,
    provisional translation; `laser_link` translation from the inspection,
    yaw set by the T4 box check.
  - wheel constants: forward sign −1, 1.4551e-5 m/count.
  - noise figures, serial device by-id paths and LiDAR settings.

  The sim `profile.yaml` schema is unchanged.
- **Launch.** The new `physical_sensors.launch.py`:
  - validates the domain the same way the live launches do;
  - writes the validated profile into `<record_dir>/session.json` with
    environment `PhysicalSensors` before starting any child;
  - starts the bridge, `rplidar_ros` and the static TF publisher, reading
    settings only from that snapshot. Launch arguments never override it.

  `practice.launch.py` is unchanged.
- **Static TF.** One publisher owns `base_link → imu_link` and
  `base_link → laser_link`, so frames never have two owners.
- **LiDAR driver.** Pin `rplidar_ros` `ros2` at `24cc9b6` in a `.repos`
  file. Launch it with the C1 settings (460800 baud, `Standard` mode,
  `angle_compensate` true) and `frame_id` `laser_link`. Driver stamps are
  host time taken before each scan is fetched. T4 measures the error before
  the stamp is called acquisition time. Add a stale-scan watchdog
  diagnostic, because the driver goes silent after an unplug rather than
  exiting.
- **Out of the ROS test gate.** `test-ros.sh` runs on clean Jazzy without
  `rplidar_ros`. The launch test checks the LiDAR node with an injectable
  executable or a "driver missing" path, not by running it.

## Testing decisions

- Test through the decoder's public interface (bytes and receipt times in,
  samples out) and through the node over a real PTY. Don't test private
  helpers.
- Decoder parity: feed identical frames to the C++ decoder and to
  `capture.py`'s `Decoder` (firmware `--emit-dir` transcripts), and compare
  accepted samples and shaft rates.
- Prior art: `test_physical_adapter.cpp` (GoogleTest, `PtyPair`), the
  `uamc_bringup` pytest launch checks, and the firmware transcript tests.
- Launch: test that the snapshot is written first and wins over conflicting
  arguments, that a bad profile is rejected before any child starts, and
  that the TF publisher outputs the profile's transforms.
- Gate: `./scripts/test-ros.sh`. T4 adds live evidence on the car.

## Tickets

Run in order. Each is blocked by the one before it.

### T1: Telemetry decoder and clock mapper

ROS-free C++ library: I1/W1 parsing on top of the CRC, the `capture.py`
validity and rate rules, and ESP32 → ROS time mapping with reset handling.

- [x] Parity test against `capture.py` on shared transcripts, including CRC
      errors, sequence gaps, the 30 ms continuity break, `E`/`M`/`B` states,
      banners and ESP32 clock wrap or reset.
- [x] Clock mapper tests: constant latency, jittered latency (offset tracks
      the minimum), drift, reset on banner and on a backwards clock.
- [x] Invalid IMU samples and non-`V` wheel frames produce no measurement.

### T2: Sensor bridge node

`sensor_bridge` executable: serial → decoder → `/imu/data_raw`,
`/wheel/twist`, `/wheel/encoder`, with diagnostics for CRC errors, gaps and
stream age. Adds the new encoder message to `uamc_interfaces`.

- [ ] End-to-end PTY test: frames in, correctly stamped messages out, with
      unit conversion, sign and covariances checked.
- [ ] Refuses a legacy-PWM banner. Re-baselines on a mid-stream banner.
      Reports a silent port as stale.
- [ ] No `/feedback/motion` publisher.

### T3: Physical profile, static TF and sensors launch

Strict physical vehicle profile, `physical_sensors.launch.py` with session
snapshot precedence, and static TF publication.

- [ ] Profile loader rejects unknown, missing, duplicate and placeholder
      fields.
- [ ] Launch test: snapshot written before children start, and it overrides
      conflicting arguments. TF output matches the profile.
- [ ] `.repos` file pinning `rplidar_ros`. Launch handles the driver being
      absent in CI.
- [ ] Bringup README section and `uamc_interfaces` README row.

### T4: Pi build and on-car check (with the user)

Code reaches the Pi by the team's workflow: push the `A3` branch to GitHub
from WSL (only with the user's go-ahead), then `git pull` on the Pi. On
2026-12-08 the Pi had the `ros:jazzy-ros-base` image but no container and no
clone of this repository, so T4 starts by setting those up. Build the
workspace plus `rplidar_ros` in a container from that image, with the
checkout bind-mounted and the ESP32 and LiDAR passed in by their by-id paths.
Run the sensors launch with drive power isolated.

- [ ] Pi clone of `jellotheman/uamc-dinoco-car` on `A3`, and a documented,
      repeatable container run command (Bringup README).
- [ ] Rates: IMU about 50 Hz, wheel about 100 Hz, scan about 10 Hz. Stamps
      are monotonic and not in the future.
- [ ] Mapped IMU and wheel stamps against receipt time. LiDAR stamp error
      against scan period.
- [ ] Box test (user): a box 30 cm ahead, then to the left, appears at
      +x, then +y, in `base_link`. Set and record the LiDAR mount yaw.
- [ ] Record the scan `angle_increment`. The stopping assessment accepts at
      most 0.01 rad (see the decisions page).
- [ ] Wiki evidence page. Tick A3 in the pre-Increment 3 plan.

## Out of scope

- Drive commands, the A2 adapter, and combining the serial owners (A6-phys).
- The EKF, `odom → base_link`, and IMU fusion choices (A4).
- The costmap and any change to `uamc_assessment` scan limits (A5 /
  A6-phys).
- A physical mode in `practice.launch.py`, and session consumers such as
  the monitor, viewer, replay and scorers.
- The camera.
