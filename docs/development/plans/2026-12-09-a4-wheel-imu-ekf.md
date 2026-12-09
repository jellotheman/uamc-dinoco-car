# A4 wheel-plus-IMU EKF plan

2026-12-09. Implementation plan for task **A4** of the
[pre-Increment 3 plan](2026-12-06-pre-increment-03-physical-navigation.md),
based on `v2` at `d092351`. Integration branch: `A4`. Decisions and their
reasons are recorded in the
[A4 decisions wiki page](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md).
Orchestrated with the `chief-of-staff` skill: one Sonnet implementer
subagent per ticket, run one after another, then an Opus review with the
`code-review` skill.

## Problem

A5 (the rolling local costmap) and the later Nav2 trial need continuous
`odom → base_link` and `nav_msgs/Odometry` from the real car. On
2026-12-08 A3 delivered stamped `/imu/data_raw` (50 Hz) and `/wheel/twist`
(100 Hz) on the car, but nothing fuses them, nothing owns `odom`, and two
known error sources are unhandled: the gyro's rest bias (about 1–4°/min of
heading drift) and the unknown shaft the wheel encoder reads (up to about
8–15 % speed error in tight turns).

## Solution

- The **sensor bridge learns the gyro bias at standstill** and subtracts it
  from `/imu/data_raw`. Standstill means the wheel encoder reads zero
  counts for a dwell time and the gyro shows no real rotation.
- The maintained **`robot_localization` `ekf_node`** fuses wheel forward
  speed and IMU yaw rate in planar mode. It publishes `odom → base_link` on
  `/tf` and `/odometry/filtered`. There is no `map` frame.
- The EKF's settings live in the **physical vehicle profile** with
  provenance, and the **physical sensors launch** starts it from the
  session snapshot like every other child.
- A **synthetic-motion test** runs the real `ekf_node` with the profile's
  settings against known straight, circle and standstill inputs in
  `./scripts/test-ros.sh`.
- An **on-car check** (pushed by hand, drive power isolated) measures
  standstill drift, settles the encoder shaft with circles in both
  directions, checks the gyro scale and measures loop closure.

## User stories

1. As the A5 author, I want `odom → base_link` on `/tf` at a steady rate,
   so that a rolling costmap can follow the car.
2. As the A5 and Nav2 author, I want `nav_msgs/Odometry` with pose in `odom`
   and twist in `base_link` (IF-STATE), so that Nav2 takes it unchanged.
3. As any consumer, I want exactly one owner of `odom → base_link`, so that
   TF never has two publishers for one edge.
4. As the operator, I want heading that doesn't creep while the car stands
   still, so that a waiting car doesn't drift off its lane in `odom`.
5. As the operator, I want the learned gyro bias, its readiness and the
   standstill state on `/diagnostics`, so that I can see whether the
   correction is active.
6. As the operator, I want the bias learner to ignore a car being turned by
   hand on the spot, so that a real rotation is never learned as bias.
7. As the team, I want the EKF settings in the reviewed physical profile and
   recorded in each session snapshot, so that a run can't silently use
   different filter settings.
8. As the operator at the car, I want the existing single sensors launch to
   also start the EKF, still without enabling actuation.
9. As a reviewer, I want the real EKF exercised offline against known
   motion, so that `./scripts/test-ros.sh` catches a broken frame, sign,
   QoS or configuration without the car.
10. As the A5 author, I want the measured standstill drift, loop-closure
    error and encoder-shaft finding in the wiki, so that I know how far to
    trust `odom`.
11. As the safety reviewer, I want the EKF kept out of `/feedback/motion`,
    so that a coasting filter can never certify standstill (IF-FEEDBACK).

## Implementation decisions

- **Gyro bias learning (bridge).** The ROS-free sensor bridge core estimates
  the gyro bias on all three sensor axes while the car is at standstill, and
  publishes bias-corrected angular velocity on `/imu/data_raw`.
  - Standstill: consecutive valid wheel frames with zero count delta for at
    least a dwell time, and every gyro sample in the window below a
    rotation guard (pivoting on the spot can leave the encoder at zero).
  - The estimate is the mean over a standstill window, then blended into the
    running bias. Learning pauses the moment either condition breaks.
  - Before the first estimate is ready, samples are published uncorrected and
    diagnostics say so (WARN).
  - A boot banner or link reset keeps the learned bias (it's a sensor
    property), but a new standstill window starts from scratch.
  - Raw values stay recoverable: corrected value + published bias.
  - Settings (enable flag, dwell, window, rotation guard, blend) are a new
    required `imu_bias` profile group with provenance. They have no C++
    defaults.
- **EKF inputs.** `twist0 = /wheel/twist` fuses only vx. `imu0 =
  /imu/data_raw` fuses only vyaw. No accelerometer, no orientation (the
  BNO055 runs in raw mode). Non-holonomic behaviour comes from a tiny vy
  process noise, not from fusing vy = 0 (the wheel twist carries 1e6
  variance on unused axes).

  > **Changed by the code review (2026-12-09, see the
  > [decisions page](../../wiki/2026-12-09-a4-wheel-imu-ekf-decisions.md)).**
  > Nothing measured sideways speed, so its covariance grew without bound.
  > The bridge now publishes `vy = 0` on `/wheel/twist` (variance from the
  > new `wheel.lateral_sigma_mps`, 0.05 m/s) and `twist0` fuses vx and vy;
  > the process noise of ax, ay and az is 0. The EKF input topics are
  > constants in the launch, not profile fields. Standstill tolerates 1
  > count per wheel frame and 2 net per window, a guard breach restarts the
  > dwell, and learning uses its own 50 ms wheel-gap limit.
- **EKF filter settings.** `two_d_mode`, `publish_tf`, `world_frame: odom`,
  frames `odom`/`base_link`, `frequency` 50, `sensor_timeout` 0.1,
  `print_diagnostics` true (the code default is false),
  `predict_to_current_time` true, `dynamic_process_noise_covariance` true,
  `smooth_lagged_data` false, a 15-value diagonal process noise and initial
  covariance. Starting values are in the research notes and are tuned on
  the car in T4.
- **Output.** `/odometry/filtered` (`nav_msgs/Odometry`, pose in `odom`,
  twist in `base_link`) and `odom → base_link` on `/tf`. No `map` frame, no
  `/feedback/motion`.
- **Profile.** A new required `localization` group holds the EKF settings
  and the two input topic names, with provenance. The launch builds the
  `ekf_node` parameter dictionary from the snapshot, never from a YAML path
  or launch arguments. Bump `profile_revision`.
- **Launch.** `physical_sensors.launch.py` starts `ekf_node` (node name
  `ekf_filter_node`) after the static TF publisher. It runs whether or not
  the LiDAR is enabled. `practice.launch.py` and the sim are unchanged.
- **Dependencies.** Declare `robot_localization` as an exec dependency of
  `uamc_bringup`. rosdep installs it in CI and in the Pi container. No new
  package: the profile, launch and snapshot convention already live in
  `uamc_bringup`.
- **QoS.** `ekf_node` subscribes with sensor-data (best-effort) QoS, so the
  A3 publishers connect. The synthetic test proves this with the installed
  version.
- **Input freshness.** The EKF coasts on the last velocity after an input
  stops and has no timeout diagnostic. A4 documents this. The bridge's
  existing stale-stream diagnostics stay the fault source, and A5 decides
  how a consumer gates on them.
- **Encoder shaft.** The EKF assumes `/wheel/twist` is rear-axle-centre
  speed. T4 settles which shaft the encoder reads. If it's one output shaft
  or the front differential, the correction is a follow-up decision with the
  user, not part of A4's code.

## Testing decisions

- Test through public interfaces: the bridge core with frames and receipt
  times in and samples out; the node over a PTY; the launch through `plan()`
  with injected node factories; the EKF through its ROS topics and TF.
- **Bias learner:** constant bias at standstill is learned and removed; a
  rotation above the guard during zero wheel counts is not learned; motion
  pauses learning; samples before readiness are uncorrected and flagged; a
  banner keeps the learned bias.
- **Profile and launch:** the new groups are required and strict; the EKF
  parameters passed equal the snapshot; the remaps and frames are right;
  the node starts in the expected order; the snapshot wins over arguments.
- **Synthetic EKF test:** start the installed `ekf_node` with the parameters
  the launch builds, plus the profile's static TF, on its own ROS domain.
  Publish best-effort `/imu/data_raw` (sensor axes, mounted at yaw −π/2) and
  `/wheel/twist` for: standstill (pose stays put), a straight line at 1 m/s
  (x grows, y and yaw stay ~0), a constant-radius circle in each direction
  (yaw and position follow the analytic circle within tolerance). Check
  `/odometry/filtered` frames, `odom → base_link` on `/tf`, finite
  covariances and that no `map` frame appears. Fail with a clear
  message if `robot_localization` isn't installed (the code review changed
  this from a skip, which would hide the QoS evidence).
- Prior art: `test_sensor_bridge_core.cpp`, `test_sensor_bridge_node.cpp`
  (`PtyPair`), `test_physical_profile.py`, `test_physical_sensors_launch.py`,
  and the domain-isolated gtest registrations in the bringup `CMakeLists`.
- Gate: `./scripts/test-ros.sh` and `./scripts/test-sim.sh quick` (as a
  regression check; the sim doesn't run the EKF). T4 adds live evidence on
  the car.

## Tickets

Run in order. Each is blocked by the one before it.

### T1: Standstill gyro bias learning in the bridge

Bridge core learns and subtracts the gyro bias at standstill. New
`imu_bias` profile group, node parameters and diagnostics.

- [x] Core tests: constant bias learned and removed; rotation guard; motion
      pauses learning; uncorrected-and-flagged before readiness; bias kept
      across a banner.
- [x] Node PTY test: corrected `/imu/data_raw` and bias keys on
      `/diagnostics`.
- [x] Profile group with provenance, required node parameters, README
      update.

### T2: EKF in the physical profile and sensors launch

`localization` profile group, `ekf_node` child built from the snapshot,
`robot_localization` exec dependency.

- [x] Profile loader rejects missing, unknown, duplicate and placeholder
      fields in the new group.
- [x] Launch test: EKF parameters equal the snapshot, inputs and output
      remapped, `world_frame` is `odom`, started with or without the LiDAR.
- [x] Bringup README: EKF section, topics, and the coasting caveat.

### T3: Synthetic-motion EKF test

Real `ekf_node` with launch-built parameters against synthetic standstill,
straight and circle inputs, registered in the bringup tests.

- [x] Standstill, straight and both circle cases pass within stated
      tolerances.
- [x] Output frames, `/tf` edge, finite covariances, no `map` frame.
- [x] Best-effort publishers connect (QoS proven on Jazzy 3.8.x).
- [x] Full `./scripts/test-ros.sh` and `./scripts/test-sim.sh quick` pass.

### Review

Two Opus reviewers run the `code-review` skill against `v2..A4`, one on
standards and one on this plan. A Sonnet implementer fixes the accepted
findings, then the full gate runs again.

### T4: Pi build and on-car check (with the user)

Push `A4` to GitHub (only with the user's go-ahead), `git pull` and
`rosdep install` in the `uamc-jazzy` container, rebuild, then run the
sensors launch with drive power isolated. The car is pushed by hand.

- [x] Rates: `/odometry/filtered` and `odom → base_link` about 50 Hz,
      stamps not in the future, EKF diagnostics OK.
- [x] Standstill: 5 minutes still. The bias is learned; heading drift with
      and without correction; x and y stay put.
      Also record `gyro_bias_windows_learned` (the learner must not starve on
      encoder jitter) and compare the learned bias with the commissioning
      value: the rest bias on z (about 0.0004 rad/s) is below one gyro step
      (1/900 rad/s), so it is resolved only through noise.
- [x] Gyro scale: one full turn by hand on a tile line, integrated yaw
      against 360°. (Reads about 6.5 % low; `gyro_scale` z 1.07 added in
      `efcfc71`.)
- [x] Encoder shaft: a full circle at steering lock each way, with the
      rear-axle-centre radius measured. Compare left and right wheel
      distances and the radius to settle input shaft, output shaft or front
      differential. Revisit the wheel speed sigma. (Axle average; the
      sigma is unchanged, see the open turn-distance item on the on-car
      page.)
- [x] Loop closure: push a marked loop and return to the start mark; record
      the position and heading error. (The two full-lock circles served as
      the loops; a separate loop run was dropped.)
- [x] Wiki evidence page. Tick A4 in the pre-Increment 3 plan.

Evidence: [A4 EKF on the car](../../wiki/2026-12-09-a4-ekf-on-car.md).

## Out of scope

- A `map` frame, global localization, and `navsat_transform`.
- Fusing the accelerometer or IMU orientation.
- A sim EKF, a sim relay for A3-shaped topics, and any change to
  `practice.launch.py` (deferred to A5/A6-sim, which need sim `odom`).
- An input-freshness gate for odometry consumers (A5).
- Code that corrects for a non-axle-average encoder shaft (a follow-up
  decision after T4).
- `/feedback/motion`, drive commands and the combined serial owner
  (A6-phys).
