# UAMC v2 handoff — groundwork for Intermediate Navigation Heat

2026-12-04. The user wants the physical adapter, proper localization, tracking and a rolling local costmap addressed on Qualification and Basic before integrating Intermediate Heat behavior. This handoff records the discussion and the available evidence. The user deferred a formal plan for numbered increments.

## Where the work belongs

The repository skill `.agents/skills/uamc-deliver-rewrite-increments/SKILL.md` maps **3 to Intermediate Navigation Heat**, **4 to Semifinal**, and **5 to Grand Finale**. Its procedure allows implementing missing prerequisites for the selected gate. Physical commissioning was already an open dependency of physical Qualification. Increment 2 verified the delivered Basic software in simulation and replay and carried physical commissioning forward. See the [scenario gates](../../design/verification-validation.md#scenario-validation-and-increment-gates) and [Basic Heat rehearsal](../../wiki/2026-12-04-basic-heat-rehearsal.md).

**Track routing belongs during Increment 3** when an assigned route requires a choice among legal exits. Before integration, obtain layout and assignment inputs if available and use named practice routes to test localization and tracking. A **global costmap is optional during or after Increment 3**, if a maneuver needs planning through a course-wide spatial grid. Dijkstra can search either a directed lane graph or a grid. The planned GraphML/Dijkstra route work concerns legal lane connections. See [sections 3–5 of the Increment 2 Q&A](../../archive/increment-2-qa.md#3-localization-and-the-ekf--decided-with-a-research-caveat) and the [Jazzy Nav2 server descriptions](https://docs.nav2.org/jazzy/getting_started/navigation_concepts/navigation_servers/).

## Work and main blockers

Updated 2026-12-05 after the Pi session and the team's AS5600 update. The
[ESP32 sensor-stream plan](../plans/2026-12-05-dinoco-esp32-sensor-streams.md) covers
the embedded work ahead of the navigation packages.

| Item | Evidence and progress | Remaining work and timing |
| --- | --- | --- |
| Pi bringup | The later Pi session ran an arm64 Jazzy container on Debian 13, exercised `rclpy` and checked camera/LiDAR device access. The containerized OpenCV probe did not establish end-to-end perception. | Pin the image, mount/build the workspace, set up reproducible device passthrough using stable mappings and run the full sensor graph on the Pi. |
| Physical adapter and ESP32 | The existing bridge appeared at `/dev/ttyACM0`. The Pi session observed the legacy command banner, malformed-command response and a reset on serial open. The new [sketch](../../../ros2_ws/src/uamc_firmware/README.md) defaults to sensor capture and offers a separate legacy PWM bench build. | Verify the exact ESP32 board and wiring. Port the v2 authorized-drive path and exercise a restrained bench with physical cutoff, neutral, expiry, steering calibration, and measured speed and health. The legacy serial behavior alone leaves these checks open. |
| BNO055 IMU stream | The team reported a marked ESP32 I2C jumper. The previous controller and archived Pi software exposed no IMU stream. The new sketch acquires accelerometer and gyro samples with explicit validity. | Confirm the board pins, address and bus timing. Flash the default build, then record the stationary bias, sample cadence, axis signs and mount pose. The IMU can be checked while the encoder is awaiting installation. |
| AS5600 wheel measurement | The AS5600 is available for mounting. The sketch reports magnet status, angle and continuous signed counts, and the Pi tool derives shaft rate. This supersedes the earlier plan to use an IMU-only profile. | Install and check the magnet and sensor with a known number of forward and reverse wheel turns. Measure shaft ratio, direction, loaded rolling circumference, noise, slip and standstill. Use wheel plus IMU for the localization path. |
| Local odometry and track localization | The sketch defines the wheel and IMU inputs for integration. A wheel-plus-IMU EKF and its drift trials are follow-up work. Named practice routes can exercise track-feature association. | Convert qualified wheel and IMU readings to stamped ROS inputs and verify time alignment, covariance and drift. Verify the bay-relative position and standstill criteria for parking. |
| TF | The 2026-12-04 inspection supplies provisional fixed camera and LiDAR offsets from the rear-axle centre. | Publish verified sensor mounts as fixed transforms on `/tf_static`, including the IMU mount. The pose estimator later publishes changing `odom -> base_link` on `/tf` as the car moves. A course-based localization source can add `map -> odom` if needed. Wheel-joint transforms are only needed by consumers that use those joint frames. |
| Rolling local costmap | The stationary LiDAR evidence includes full native sweeps and a rough forward-axis check. Simulated development and offline replay can start before the physical profile is ready. | Bind acquisition-stamped `LaserScan`, scan axes, footprint, continuous odometry and sensor TF. Check obstacle marking, clearing, unknown space and stale data. Keep motion authority's independent stopping assessment. |
| Nav2 Controller Server and RPP | The delivered practice stack uses in-process `uamc_tracking::lane_steering`. RPP is the first candidate for controller trials on Qualification and Basic. | Evaluate the Jazzy plugin with feasible stamped paths, qualified odometry and costmap. Adapt outputs to Ackermann requests upstream of authority and test limits, cancellation and lost inputs. |
| MPC | Candidate if the RPP comparison exposes a tracking or maneuver gap. | Needs calibrated vehicle dynamics and sufficient onboard timing. |
| Track routing and global costmap | Named routes can cover assigned practice movements. Legal branch selection belongs in Increment 3 where the course needs it. | Obtain the layout and legal assignments for a directed lane graph. Add a global costmap only if a maneuver calls for course-wide free-space planning. |
| Track and event acceptance | Increment 2 evidence covers simulation and replay. Old practice runs help seed track and perception checks. | Obtain organizer layout, route, parking and operating procedures, validate actual course markings, and exercise the live operator workflow with a teammate. |

Qualify the chosen tracker against Qualification and Basic before adding the Intermediate signal, roundabout, assigned exit and parking. Compare path error, clearance, measured stopping, response to input loss, and onboard timing. Keep simulated, bench and physical practice evidence labeled by environment.

## What calibration can reuse from the Pi

The old `~/uamc_pi/runs` and `~/uamc_pi/best_runs` are valuable baseline evidence. The local archive contains 35 original CSVs, three curated duplicates, config snapshots and representative frames. Match runs to their saved settings and align overlay video with CSV rows where supported. The logs contain lane error/confidence, run state, steering and throttle **requests**, reduced obstacle and sign distances, and loop duration.

| Area | What the old runs can contribute | What still needs measuring |
| --- | --- | --- |
| Camera and lanes | Recover resolution, lane sampling rows, tape and lighting examples, sign setup and failure scenes. Known distances or surveyed track marks visible in footage can provide scale checks. | Raw calibration images at the deployed resolution for lens distortion and ground projection. Best-run configs carry no measured camera tilt. The current visual estimate is in the inspection note. |
| Steering, throttle and stopping | Use the recorded command ranges, turn/stop behavior and coast assumptions to pick realistic bench samples and regressions. | Actual wheel angle versus command, loaded speed versus output, mechanical center, neutral/brake behavior, and measured stopping distance. |
| LiDAR | Use obstacle thresholds and forward-direction settings to seed regressions. The newer stationary records contain full native revolutions and the box displacement experiment. | Live ROS scan timestamps, orientation and validated ray coverage. A single closest range in each old row is insufficient to reconstruct a costmap. |
| Timing and localization | Analyze loop timing tails and where lane tracking failed. Footage with recoverable scale and sync can support clearly labeled approximate motion estimates. | A qualified motion/pose source, independent position or speed reference, and timestamp bounds. A logged loop duration gives no direct end-to-end frame-age measurement. |

## Where to resume

- Work in `Ubuntu-24.04` WSL under `$HOME/projects/uamc-v2`. The Windows project is a pointer. V1 reference is `$HOME/projects/uamc`. Local and remote `v2` were both at `6525bf6`. Preserve local inspection edits in `docs/wiki/index.md` and `docs/reference/dinoco-vehicle-inspection.md`. Commits and pushes originate from WSL.
- Use the [inspection note](../../reference/dinoco-vehicle-inspection.md) for actual device findings, measured heights, provisional extrinsics and the two-position LiDAR check. Read v1 `docs/development/vehicle-commissioning-checklist.md` and `ros2_ws/src/io/README.md` for existing real backend and camera work. See the V2 [actuation](../../design/interface-control.md#if-actuation) and [feedback](../../design/interface-control.md#if-feedback) interfaces.
- Evidence is under `$HOME/.local/state/uamc/rewrite-delivery/increment-02-evidence/`. Read `s8/closeout-inventory.md` and `vehicle-adapter-offline/README.md`. `physical-dinoco-inspection-2026-12-04/` contains the legacy archives and stationary captures. The sensor-only MCAP under `ros-sensor-replay/` was exported and inspected with `ros2 bag info`. Live playback was deferred when the user redirected the work to the physical adapter.
- The physical cutoff stayed engaged for inspection and the ESP32 command port was left closed. Use approved access for another SSH session. Do not assume a USB bridge or the published firmware sketch establishes the installed safety behavior.
- Offline checks passed all 12 v2 serial fixture cases and all 17 v1 backend checks. The separate v1 pseudo-terminal integration missed the neutral frame at health expiry in one combined run and passed twice in isolation. Recheck this timing behavior when porting.

## Suggested skills

- `chief-of-staff` for lightweight delegation and dated wiki notes. The user prefers Terra for independent read-only work and Sol for harder review.
- `codebase-design` for the physical adapter and tracker interface boundaries.
- `diagnosing-bugs` if the pseudo-terminal neutral timing fails again.
- `uamc-deliver-rewrite-increments` when the user explicitly selects a numbered delivery. Follow the user's preference to avoid issue-tracker-dependent implementation workflows.
