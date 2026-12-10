# A6-phys supervised physical trial decisions

2026-12-10 · `v2` at `3d07578` · Task **A6-phys** of the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md).
Implementation plan and tickets:
[A6-phys plan](../development/plans/2026-12-10-a6-phys-physical-trial.md).
This page is the Chief of Staff record for A6-phys. Later findings are added
as new dated entries. Earlier entries are marked superseded, not rewritten.
Inputs come from [A6-sim evidence](2026-12-10-a6-sim-rpp-evidence.md),
[A5 on the car](2026-12-09-a5-costmap-on-car.md),
[A4 on the car](2026-12-09-a4-ekf-on-car.md),
[A3 decisions](2026-12-08-a3-sensor-bridge-decisions.md) and the
[A2 result](2026-12-06-a2-physical-actuator-adapter.md). Code claims cite
`v2@3d07578`.

## History

- **2026-12-10, session start.** Started from the
  [A6-sim close handoff](../development/handoffs/2026-12-10-a6-sim-close.md).
  The Pi was off. The user asked for car-free tickets first, a stop after
  them, and car tickets later in one sitting if possible.
- **2026-12-10, context.** The user asked that measurements be looked up or
  calculated before asking for them. Sources read: the repo, v1
  (`/home/sreer/projects/uamc`), the pre-v1 team repository
  `iamepic24/dinoco-autonomous-car` at `8b8262d`, the legacy run archive in
  `~/.local/state/uamc/rewrite-delivery/increment-02-evidence/`, and the whole
  TechFest site (unchanged since 2026-10-30, matching the repo's reference).
- **2026-12-10, user answers.** The course will be taped on a dark sheet or
  blanket; Basic on the car moves to Increment 3; car tickets wait until the
  user is back.
- **2026-12-10, plan written.** The plan and this page were written as
  proposals. No code had changed.
- **2026-12-10, decisions confirmed.** The user confirmed D1–D9 as proposed
  and started Phase A ("go wild").

## Facts found on 2026-12-10

### Already recorded, or calculated

| Need | Value | Source |
| --- | --- | --- |
| Steering limit | atan(0.232 / 0.410) = **0.515 rad** (29.5°), symmetric, from the wider (right) lock | Turning radii in [A4 on the car](2026-12-09-a4-ekf-on-car.md) |
| RPP minimum radius | **0.410 m** | Same |
| Tightest track curve | 0.665 m to the inner lane centre, needing **0.336 rad** (19°); outer lane 1.035 m, 0.221 rad | TechFest tight-curve drawing |
| Body clearance on that curve | front outer corner at 0.817 m vs paint edge 0.84 m: **2.3 cm**; rear inner corner about 7 cm | Footprint from U3 (front 0.281 m, sides 0.1025 m) |
| Lane geometry | 35 cm clear, 2 cm paint, so **0.37 m** between line centres; matches `paint_center_spacing_m` | TechFest markings |
| Camera calibration target | The start board: **7 × 6 squares of 5 cm** (35 × 30 cm), 6 × 5 inner corners. The site says it is meant for camera calibration | TechFest start drawing |
| Obstacle visibility ahead | A 160 mm car is in the scan from about **0.17 m to 2 m** ahead; a 120 mm one from about 0.63 m | A5 tilt (175 mm, about 5° down) |
| Camera access | V4L2, device index 0, MJPEG, 1280 × 720 requested at 30 fps, buffer size 1 | Pre-v1 `run.py`; v1 `uamc_io/camera_capture.py` |
| Camera mount (estimate) | 235 mm ahead, 0 lateral, 205 mm above the floor; pitch 15–30° by eye | Vehicle inspection |
| Focal length (rough) | about 700 px at 1280 × 720, set from a sign distance, not a calibration | Pre-v1 `config.py` |
| Raw actuator range | centre 1500 µs; steering ±400 µs, positive right; ESC ±300 µs; 300 ms watchdog | Firmware README |
| Standstill from the encoder | reads exactly 0 at rest; one count is ±0.0024 m/s, under authority's 0.015 m/s threshold | [A3 on the car](2026-12-08-a3-sensor-bridge-on-car.md) |
| Drive firmware streams sensors | the `LEGACY_PWM` build sends `I1`/`W1` frames too | `dinoco_controller.h` at `3d07578` |

### What the pre-v1 run logs show

The archive has 35 run logs and 3 curated copies (`t, state, error,
confidence, steer, throttle, obstacle_m, sign_m, loop_ms`), from 2026-11-08
and 2026-11-09:

- **Throttle** 0.30–0.52 moved the car; the best indoor lap used a constant
  0.40, the outdoor run 0.45–0.52. The team's speed figures (0.12–0.17 m/s)
  are labelled guesses in their config.
- **Steering** hit ±1.0 (full command) for up to 54 % of a run, and in 29 % of
  the final lap.
- **No speed, position or angle was logged.** So the logs give safe command
  ranges for the sweep, but no steering-to-angle or throttle-to-speed table.
  Those need T10.

## Decisions on 2026-12-10

Proposed by the supervisor and confirmed by the user on 2026-12-10.

### D1. One serial owner

**Options.**

1. *A combined `vehicle_link` node.* The A2 serial transport owns the port and
   forwards telemetry lines to the A3 bridge core.
2. *The bridge owns the port; the adapter sends drive frames to it over a
   topic.* Adds a hop and loses the adapter's write-completion accounting,
   which A2's reviews hardened.
3. *New firmware* with a combined banner. Not needed: the drive build already
   streams the sensors.

**Recommendation: 1.** Both reviewed cores stay intact; only the port
ownership moves. The sensors-only mode stays for sessions that must be
unable to drive (D1 of A3 holds for them).

### D2. Standstill source

Publish `/feedback/motion` from the encoder in `vehicle_link`: `valid` only
while the wheel stream is fresh and tracking (`V` state), speed from the
same speed `/wheel/twist` uses. Not the EKF (IF-FEEDBACK). A tangled cable
can make the wheels slide without the encoder turning (A5); the cable rule
stays.

### D3. Input health

- `odometry_trusted` follows the bridge's IMU and wheel topic-status
  diagnostics (T3). It only matters to `rpp`; `lane_steering` steers in the
  body frame and doesn't use odometry.
- The A5 costmap runs and is recorded on the car (CPU measurement, G3) but
  doesn't steer; the RPP host keeps its empty costmap (A6-sim D2a). Stopping
  stays with `uamc_assessment`, which checks scan freshness itself. So the
  "costmap keeps its last obstacles" item has no consumer in A6-phys; it
  moves to whichever later task first steers from that costmap.
- A slip check (wheel speed against the IMU) is deferred: it can't see
  straight-line slip, and the cable rule covers the case seen in A5.

### D4. Physical launch

**Options.** (1) `environment:=physical` in `practice.launch.py`; (2) a
separate physical practice launch.

**Recommendation: 1.** One session format, so the monitor, operator view,
recorder and replay work unchanged. `physical_sensors.launch.py` stays for
sensor-only sessions. Physical accepts only `task:=qualification` for now.

### D5. Camera driver

**Recommendation:** a maintained driver (`usb_cam` or `v4l2_camera`), chosen
in T1 by MJPEG support, timestamp source and CPU on the Pi 5. Porting v1's
Python node is the fallback. Resolution 640 × 480, the size perception was
tuned on in the sim; the camera gave 14.2 fps at both sizes in the
inspection.

### D6. Camera calibration

- **Intrinsics:** about 20 photos of the printed start board, computed
  offline in WSL (no window needed on the Pi).
- **Mount:** one photo of the board lying flat on the floor at a taped spot
  ahead of the car gives the camera's height, pitch and position. It is
  compared with the hand estimates.
- The same board is on the real start line, so Increment 3 can recheck the
  calibration there.

### D7. Actuator calibration

The run logs give ranges, not a table, so the car measures itself:
`actuator_sweep` steps throttle on straights and steering in slow circles,
reading the encoder and gyro over the same serial link. The steering angle
comes from the circle: κ = yaw rate / speed, angle = atan(0.232 · κ). The
gyro scale 1.07 (A4) is applied. Full lock is checked against the
hand-measured radii. The file is committed with its provenance, like the
physical profile.

### D8. Basic on the car

Moved to Increment 3 (user, 2026-12-10). The real track marks stop lines
and crosswalks in white; Basic's coloured marks exist only in the sim.

### D9. Tracker on the car

Start with the default `lane_steering`, then repeat with `rpp` on the same
course (T12). The user chooses the default from the car's results.

## T1 research on 2026-12-10

A Sonnet researcher compared the drivers and calibration paths from the
package sources at their Jazzy release tags. Details and citations:
[camera driver and ESC research](../reference/camera-driver-and-esc-research.md).

- **D5 settled: `usb_cam` 0.8.1.** `v4l2_camera` 0.7.3 has no MJPEG and
  stamps with `now()` after the copy. `usb_cam` decodes MJPEG with ffmpeg to
  `rgb8` (lane perception converts any colour encoding) and stamps from the
  V4L2 buffer time plus a clock shift measured once at start.
- **D6 settled: plain OpenCV in a repo tool**, for both intrinsics and the
  mount. `camera_calibration`'s tarfile mode writes no file, reads only PNG or
  PGM, and its upload option is broken.
- **Found: lane perception refuses a real calibration.** As of `v2@3d07578`,
  `lane_perception.cpp:70-81` rejects `camera_info` with any distortion
  above 1e-8 and projects with `P`. Supervisor decision on 2026-12-10: T4
  teaches lane perception the full plumb-bob model (projecting ground points
  with K and D, `cv::projectPoints`) instead of rectifying every frame with
  `image_proc`. It costs no per-frame CPU on the Pi, and the sim's D = 0
  gives the same result as before, which `test-sim` checks.
- **Found: `usb_cam` mangles `/dev/v4l/by-id/...` paths** (its symlink
  resolver gives `/video0`). The Pi container maps the camera's by-id path to
  a fixed device name, and the profile names that device (T6 setup script).
- **Found: `usb_cam` throws on device loss** and publishes a black frame on a
  decode failure. Both read as "no lane" downstream, which mission already
  treats as stale or invalid. The physical launch doesn't respawn it.
- **Risk noted:** the clock shift is measured once, so a clock step on the Pi
  after start would offset camera stamps. Check stamps against receipt in T9.
- **ESC:** hold neutral at least 3 s after ESC power-up, never command below
  neutral (the first reverse pulse only brakes), expect a dead band, step in
  small increments with neutral between steps. Our ESC's dead band and mode
  are unknown; the sweep measures them.

## T2 vehicle_link on 2026-12-10 (`cb5debc`)

A Sonnet implementer built `vehicle_link`. Full clean `test-ros.sh`: 1015
tests, 0 failures. Details are in the
[bringup README](../../ros2_ws/src/uamc_bringup/README.md) "Vehicle link"
section.

- **Seam:** the A2 transport gained an optional line sink that sees every
  complete line after its own A2 rules. `vehicle_link` queues the lines
  (1024, drops overflow) and a consumer thread feeds the A3 bridge core, so
  publishing never delays a drive write. The bridge's ROS side moved into a
  `SensorBridgeEngine` shared by `sensor_bridge` and `vehicle_link`.
- **Firmware:** in `vehicle_link` the bridge expects the `LEGACY_PWM` banner;
  a `SENSORS` or repeated banner fails the link with no reconnect (the A2
  rule).
- **`/feedback/motion`:** one message per wheel sample (about 100 Hz), valid
  only on a tracking `V` sample with a continuous rate, speed the absolute
  `/wheel/twist` speed, stamp the wheel sample's. While the wheel stream is
  stale or the link is down it publishes `valid: false` every 50 ms
  (`motion_feedback.stale_report_period_ms`, profile revision
  `physical-2026-12-10-6`).
- **Diagnostics are named after the node:** `vehicle_link: imu topic
  status`. Supervisor decision: T3 takes the status names as parameters, so
  either node name works.
- **To watch on the car:** while idle the transport waits in 10 ms steps, so
  telemetry receipt times are quantised to 10 ms; the clock mapper's lower
  envelope should absorb it. T7 compares stamp lags with A3's.
- **Process note:** the red step was compile-level for most tests.

## T3 odometry trust on 2026-12-10 (`9fc1cf5`)

Full clean `test-ros.sh`: 1025 tests, 0 failures. `test-sim.sh qual` and
`qual --tracker rpp`: 4 of 4 each, no reruns.

- Mission parameters `required_diagnostics` (exact status names; empty, the
  default, turns the gate off and skips the subscription) and
  `diagnostics_max_age_s` (3.0 s, two lost 1 Hz reports). Only OK trusts.
  Details: the mission README, "Sensor health gate (car)".
- The gate sits in the odom-frame tracking branch only, so `lane_steering`
  is unaffected; with `rpp` a failing status gives "Cannot track: odometry
  not trusted: diagnostic '...' is WARN" in `MissionStatusV2.reason`.
- T6 must set `required_diagnostics` to the two `vehicle_link: ...` names.

## T4 camera on the car on 2026-12-10 (`3e3451c`, `cefe194`, `f778310`)

Full clean `test-ros.sh`: 1170 tests, 0 failures on the second run (see the
flake below). `test-sim.sh quick` 2 of 2 and `qual` 4 of 4, no reruns.

- **Perception:** `lane_perception` reads `camera_info` through a new camera
  model, accepts `plumb_bob` and `rational_polynomial`, and projects ground
  points through `K` and `D`. With `D` = 0 it keeps the old `P` formula; a
  dense-grid test and the sim gates show no change.
- **Profile** (`physical-2026-12-10-7`): `mounts.camera_link` (0.235, 0,
  0.163) with a PROVISIONAL pitch of 0.30 rad until T9; a `camera` group for
  `usb_cam` (`/dev/video0`; by-id paths are refused because of the `usb_cam`
  resolver bug) and a `perception` group (rear-axle height 0.042, brightness
  145 CHOSEN, spacing 0.37). The camera link and optical frame are on
  `/tf_static`. `camera_calibration.yaml` is not committed until T9, and the
  loader refuses a missing or mismatched file.
- **Tools** in `uamc_bringup/scripts/`: `camera_capture`,
  `camera_intrinsics` (rejects under 10 views or RMS above 1 px) and
  `camera_mount` (one floor photo; height, pitch and roll come from the
  floor, forward and lateral offset and yaw only as good as the tape).
  Command reference: bringup README, "Camera calibration tools".
- **For T9:** put the board's near edge 0.50–0.60 m ahead, measure to the
  printed squares, keep it square to the car; take a second floor photo at
  another spot and compare.
- **Flake:** the first clean run failed 2 cases in `mission_nav2_host_test`
  (mission unchanged by T4; one printed a lane-evidence-lost fault). The
  package passed alone twice and the full rerun passed. Added to the
  parallel-ctest flakes for the review to look at.

## T5 actuator sweep and limits on 2026-12-10 (`cc1f38a`, `711b661`, `c52b7af`)

Full clean `test-ros.sh` passed. `test-sim.sh quick`: the first run failed
`basic nominal` with the known `local_costmap` SIGSEGV at shutdown (exit -11,
the A5 upstream bug); the rerun passed both cases. The implementer hit the
usage limit mid-gate and was resumed after the reset.

- **Limits** (profile `physical-2026-12-10-8`, new `vehicle:` group):
  wheelbase 0.232, measured lock radii 0.341 / 0.410, `min_turn_radius_m`
  0.410, `max_steering_rad` 0.515. `trackers.yaml` gained `rpp_car` (radius
  0.410); the sim's `rpp` stays at 0.425.
- **`actuator_sweep`** (`bench`, `throttle`, `steer`): caps of throttle
  [0, 0.45] and steering ±1 checked at plan time and per send; typed `go`;
  at least 3 s of neutral after the handshake; resend every 50 ms; neutral
  within about 250 ms on Enter, EOF or a signal; aborts on wheel or IMU stall
  (200 ms), overspeed, motion-time cap, firmware reset or cable pull. Mutation
  checks: breaking the resend, Enter, guard and overspeed rules made the right
  tests fail.
- **`actuator_fit`** writes the A2 calibration file and a report; a real-loader
  test accepts its output. Steering sign comes from the data. Full-lock radii
  are compared with the hand measurements. Many named rejection codes; no
  extrapolation.
- **Supervisor decision on 2026-12-10 (T5b):** the sweeps ran every step back
  to back, up to about 2 m each, which one person can't manage on a blanket
  course. T5b adds operator-paced steps (neutral, wait for standstill,
  reposition, confirm the next step), keeping every abort rule.
- **For T6:** if the measured right lock is under 0.515 rad, the adapter
  refuses the profile limit, so `max_steering_rad` and `min_turn_radius_m`
  are lowered together; the practice cruise speed (0.16 m/s) must be at least
  the measured minimum moving speed.
- **For T10:** the encoder reads about 13 % short in tight hand-pushed turns
  (A4), which would bias curvature and the radii; the full-lock check against
  the tape shows how much.

## T5b operator-paced sweeps on 2026-12-10 (`5a46abf`)

Full clean `test-ros.sh` passed on the second run; the first failed
`mission_nav2_host_test` (`ANewRunDoesNotInheritAFailedRunsHold`) again, the
second time in A6-phys (see T4). The review must look at it.

- `throttle` and `steer` are operator-paced by default: after each step,
  neutral; wait for rest on the encoder (≤ 0.02 m/s for 0.5 s); print the
  step's distance and the next step; `n` + Enter runs it (only after the
  prompt and only at rest), `q`, EOF or a signal ends the run. Any input
  during a step stops it. Neutral is resent and stall checks run while
  paused; no rest within 10 s ends the run. `--fixed-schedule` keeps the old
  behaviour; `bench` is always fixed.
- Pauses are marked in the recording; `actuator_fit` ignores them and fits
  the same table.
- Three of six mutation checks were caught only by a hang, not a failing
  assertion; the review should check that these tests have timeouts that
  fail.
- The session restart interrupted T5b once; the implementer was resumed from
  its uncommitted edits.

## T6 physical launch on 2026-12-10 (`94af84a`, `b3d2677`, `f6db460`)

The implementer lost its API connection twice and was resumed each time from
its committed work. Full clean `test-ros.sh`: 1418 tests, 2 failures, both
`mission_nav2_host_test` `ANewRunDoesNotInheritAFailedRunsHold` (the third
time in A6-phys); the mission package alone passed. `test-sim.sh quick`
2 of 2. Supervisor decision: `qual`, `basic` and replay run once, from one
build, after the review.

- **Gate builds.** On 2026-12-10 the user questioned repeated builds. Each
  ticket had ended with a full clean `test-ros.sh`, and every `test-sim.sh`
  call builds again. From now on: `--incremental` during tickets, and one
  clean build at the end of Phase A, reused by every sim mode and replay.
- **Graph:** `practice.launch.py environment:=physical task:=qualification`
  starts `vehicle_link`, static TF, the EKF, `scan_watchdog`, the LiDAR, the
  A5 costmap, `usb_cam`, lane perception, stopping assessment, mission
  (`tracker:=rpp` runs `rpp_car`), `motion_authority` bound to
  `/physical/backend` and `/feedback/motion`, the session monitor, operator
  view and recorder. No sim nodes.
- **Refusals before any node starts:** Basic, sim-only options, missing or
  mismatched camera or actuator calibration, a steering lock below
  `max_steering` (with the advice to lower both vehicle limits), cruise speed
  below the minimum moving speed, domain 97, a second session in the domain.
- **Profile `-9`:** an `actuator` group (calibration file, `max_speed_mps`
  0.24, chosen). `session.json` records the environment, profile, both
  calibration files with SHA-256, and the actuator check. Scorers refuse a
  physical session ("not scored"); replay plays it.
- **Scripts:** `car_probe` / `scripts/car-probe.sh` (rates, stamp lags,
  `/feedback/motion`, diagnostics, lane and mission status, CPU) and
  `scripts/pi-setup.sh` (rosdep, build, check list). The webcam needs the
  container recreated with the by-id node mapped to `/dev/video0` (bringup
  README).
- **Open for the review and Phase B:** `validate_caps` has no tolerance, so a
  measured right lock of 0.5149 rad is refused against 0.515; RPP's
  `regulated_linear_scaling_min_speed` 0.10 vs the measured minimum moving
  speed; the operator view has no car pose on the car; raw 640 × 480 RGB
  recording load on the Pi.

## Code review on 2026-12-10 (`3d07578..b982e52`)

Two Opus reviewers ran the `code-review` skill, one on standards and one on
the plan. The reports are supervisor notes and aren't committed. Accepted
findings, by severity:

- **Blocker for the car: the drive firmware's banner.** In `LEGACY_PWM`
  mode the firmware sends `READY,UAMC,1,LEGACY_PWM` once, 3 s after boot,
  while telemetry starts at once. The A3 run showed that opening the port
  may not reset the ESP32, and a reset prints boot lines the strict A2
  handshake rejects. So `vehicle_link` and `actuator_sweep` would likely
  time out or fail at the handshake. **Supervisor decision:** the firmware
  answers a query line with its banner (and holds neutral), and the host
  handshake flushes, sends the query until the banner arrives, and tolerates
  a bounded number of unknown or partial lines while still failing on
  `FAULT` or `SENSORS`. The user reflashes in T7 anyway; this adds
  `test-firmware.sh` to the gates.
- **Steering limit rounded up.** atan(0.232 / 0.410) = 0.51493 rad, so 0.515
  is tighter than the measured lock. Refusing in `validate_caps` is correct
  (no tolerance: the authority must never command past the measured
  envelope). Profile becomes 0.514 rad with a 0.411 m minimum radius (also
  `rpp_car`); after T10 both come from the smaller measured lock, rounded
  down and up respectively.
- **Sweep tests hang instead of failing** (unbounded joins, a 300 s
  confirmation timeout equal to the ctest timeout, a non-atomic stop flag),
  which also leaves `/tmp/uamc-sweep-*` folders behind.
- **No neutral on the exception path** of `actuator_sweep` and
  `vehicle_link` (an escaped exception reaches `std::terminate`; only the
  firmware watchdog would stop the car).
- **Constructor-failure race in `vehicle_link`:** the relay's thread can
  call into the transport while it is destroyed.
- **Root bypasses the port's exclusive open** (`TIOCEXCL`), and the README
  documents `docker exec -u 0`; add an advisory lock on the port in the
  transport.
- **Flake root cause:** `ANewRunDoesNotInheritAFailedRunsHold` (added in
  A6-sim, `c225f7d`) reads the run id after mission may already have faulted
  the run and the test peer cleared it. A test race made likelier by
  parallel load, not a mission bug; take the id from the goal handle.
- **Smaller:** `LineSink::on_line` gets a trailing newline on one path;
  duplicated drive-message mapping between `vehicle_link` and
  `physical_adapter`; missing includes; a boolean flag argument; a doubled
  include; IF-ACTUATION should record the commissioning tool's exception;
  the idle-read timing change in the transport needs its reason stated.
- **Closed, not a problem:** RPP's `regulated_linear_scaling_min_speed`
  (0.10) vs cruise 0.16. The host turns RPP's output into curvature, so its
  speed cancels; mission alone sets speed.
- **Noted for T10:** `actuator.max_speed_mps` 0.24 is chosen, not measured;
  if the sweep's top speed is lower, the launch refuses and the profile is
  edited. The encoder reads short in tight turns, which makes measured locks
  look larger; the taped radii decide.

## F1 drive firmware handshake on 2026-12-10 (`90d72b7`, `ffb215f`, `404dc5a`, `b242987`, `3ed4bab`)

**User decisions on 2026-12-10:** rename the drive build from "legacy PWM"
to DRIVE (the old name described the command format, not old firmware), and
make DRIVE the default upload, so the repo's firmware is what the car runs.

- **Firmware:** `UAMC_ENABLE_DRIVE`, default 1 (`run_tests.sh` fails if it
  isn't); banner `READY,UAMC,2,DRIVE`, fault `FAULT,UAMC,2,PWM_ATTACH`. A
  `Q` line forces neutral, ends any motion without refreshing the watchdog,
  and resends the banner; it is ignored during the 3 s startup neutral, and a
  query within 100 ms of a banner isn't answered twice. The sensors-only
  build (switch 0) ignores it.
- **Host handshake:** flush, send `Q` at once and every 250 ms; tolerate up
  to 32 unknown, partial or bad-CRC lines (ESP32 boot text is about 10);
  fail at once on SENSORS, FAULT, an oversized line or the old
  `LEGACY_PWM` banner (with "reflash the DRIVE build"). No query after the
  banner; every A2 rule unchanged.
- **`sensor_bridge`** reads DRIVE firmware with or without a banner and never
  writes a byte (PTY-tested), so the sensors-only launch still works and still
  can't drive.
- **Tests:** runtime red seen for every new handshake, sweep and
  `vehicle_link` test before the fix; `test-firmware.sh` passes both builds.
- **Fail-safe edge case:** if a banner reached the host more than about
  150 ms after a query was answered, a later query could draw a second banner,
  which ends the session. The link then refuses to drive; restart it.

## F2 review fixes on 2026-12-10 (`2842427` to `4ae0d7d`)

All accepted findings fixed, each with a test that failed first at runtime
(compile-level only for the shared mapping). Incremental `uamc_bringup` and
`uamc_mission` suites passed.

- **Port lock** (`flock`, held for the link's life) on top of `TIOCEXCL`, so
  `vehicle_link`, `physical_adapter` and `actuator_sweep` exclude each other
  even as root. `LineSink` lines never carry `'\n'`; `on_link_down` takes the
  reason, removing the callback into a dying transport.
- **Neutral on an escaped exception** in `actuator_sweep` and
  `vehicle_link`. `physical_adapter`'s `main` isn't wrapped: it isn't used on
  the car (`vehicle_link` replaces it), noted for a later task.
- **Sweep tests fail instead of hanging** (bounded joins, short confirmation
  timeout in tests, atomic stop flag); no `/tmp/uamc-sweep-*` left. The three
  earlier hang mutations now fail in 26–80 s. `test_actuator_sweep` takes
  about 195 s of its 300 s ctest limit, a margin to watch under load.
- **Steering limit:** 0.514 rad and 0.411 m (profile `physical-2026-12-10-10`,
  `rpp_car` 0.411). The validator enforces the rounding rule exactly: the
  limit is atan(wheelbase / wider radius) rounded down to 3 decimals, the
  radius wheelbase / tan(limit) rounded up; `actuator_fit` recommends both by
  the same rule (`steering_limits.py`).
- **Flake fixed in the test:** the run id now comes from the goal handle; a
  1.5 s injected delay reproduced the old failure and passes now.
- **Docs:** IF-ACTUATION records the commissioning tool's exception and the
  port lock; the bringup README states the idle-read timing change.

## Phase A gates on 2026-12-10 (`d4b14a1`)

Run once, one after another, from a single clean build (the `test-ros.sh`
install reused by the sim and replay):

| Gate | Result |
| --- | --- |
| `./scripts/test-ros.sh` (clean) | 1462 tests, 0 failures, 2 skipped |
| `./scripts/test-sim.sh all --install-base` | 10 of 10, first run |
| `./scripts/test-replay.sh --install-base` | passed |
| `./scripts/test-firmware.sh` | host tests and both ESP32 builds passed |

Phase A (T1–T6, review, F1, F2) is complete. The step-by-step procedure
for the car is the [car commissioning runbook](../guides/car-commissioning.md).
Nothing has run on the car; Phase B waits for the user.

## T7 Pi setup on 2026-12-10 (Pi on `185534a`)

Phase B began with the car on, the cutoff pressed and the Pi on a USB power
bank. Everything below is **on the car**.

- **Read-only checks first.** The Pi checkout was still on `v2` at
  `f6b1957`; the container lacked `ros-jazzy-nav2-controller`,
  `ros-jazzy-nav2-regulated-pure-pursuit-controller` and `ros-jazzy-usb-cam`.
  The webcam is `/dev/v4l/by-id/usb-Sonix_Technology_Co.__Ltd._Lenovo_FHD_Webcam_Audio_SN0001-video-index0`
  and offers MJPEG 640 × 480 at up to 30 fps. Opening the ESP32 port does
  **not** reset the board (no boot text; the stream continued mid-sequence),
  as in A3, so the host query handshake (F1) is what gets the banner.
- **Pi checkout** moved to `A6-phys` (`185534a`) by `git fetch` and
  `git checkout`; no new push was needed.
- **Container recreated** with the webcam's by-id node mapped to
  `/dev/video0`, after `docker commit uamc-jazzy uamc-jazzy:configured`
  (3.27 GB image). The host's `video` group is gid 44, the same as in the
  image, so it was added by number (`--group-add 44`). Committing took longer
  than the SSH command's 400 s limit; it completed anyway.
- **`pi-setup.sh`:** about 16 min in all. The build itself took about 4 min
  (11 packages; the slowest `uamc_operator` 68 s, `uamc_bringup` 56 s,
  `uamc_mission` 51 s); the rest was the apt install over the hotspot. It
  rebuilt everything because it builds with `BUILD_TESTING=OFF` and earlier
  builds had tests on. All package and device checks passed; the two
  calibration files are missing, as expected before T9 and T10.
- **Firmware:** the user flashed the DRIVE build before powering the car. One
  `Q` line from the Pi was answered with `READY,UAMC,2,DRIVE`.
- **Sensor probe** (`physical_sensors.launch.py`, which never writes to the
  port, plus `usb_cam` alone; `car_probe` 20 s; all on domain 78 — a first
  probe on the unset domain 0 saw only the camera):

  | Stream | Rate | Stamp lag p50 / p95 / max | A3 (p50) |
  | --- | --- | --- | --- |
  | `/imu/data_raw` | 50.08 Hz | 8.6 / 9.5 / 33.9 ms | 8.0 ms |
  | `/wheel/twist` | 100.16 Hz | 1.4 / 4.2 / 28.5 ms | 0.7 ms |
  | `/scan` | 10.00 Hz | 100.4 / 101.1 / 102.7 ms | 100 ms |
  | `/odometry/filtered` | 49.9 Hz | 0.7 / 1.1 / 3.7 ms | |
  | `/camera/image_raw` | 13.8 Hz | **762 / 767 / 768 ms** | |

  All bridge, EKF and scan diagnostics OK; gyro bias learned. CPU of the
  graph 15.8 % of one core (4 cores), SoC 38 °C. `/feedback/motion` is
  silent, as expected: only `vehicle_link` publishes it. The `vehicle_link`
  stamp-lag comparison with A3 (its 10 ms idle-read steps) needs the full
  physical launch, which refuses to start until T9 and T10 write the
  calibration files, so it moves to T11.
- **Found: `usb_cam` 0.8.1 stamps images up to 1 s early.** A first run
  showed 276 ms of lag, the second 762 ms, constant within a run. Raw V4L2
  (`v4l2-ctl` against `CLOCK_MONOTONIC`) delivers frames 32–36 ms after
  their buffer stamp (the inspection saw 36 ms), so the camera is fine. The
  cause is in `usb_cam`'s `utils.hpp:97`: the realtime clock's `tv_usec` is
  divided by 1000, so the one-time clock shift loses its sub-second part and
  every stamp is early by a random 0–1 s fixed at node start. Mission drops a
  lane observation older than 0.35 s by stamp, so lane following could not
  have worked on the car. Upstream fixed it in `ee0a2f76`, merged as
  `501af3d4` (0.8.1 plus that one line); no release has it. Built from source
  at `501af3d4` on the Pi, the lag was **36.7 ms p50** on two separate starts
  (14.1 fps). **Supervisor decision:** pin `usb_cam` at `501af3d4` beside
  `rplidar_ros` and build it on the Pi (fix ticket F3).
- **Camera rate:** about 14 fps although 30 is requested; the camera is in
  aperture-priority auto exposure, which lengthens exposure in a dim room.
  Lane perception runs per frame, so this sets its rate; recheck in the
  course's light in T11.
- **Power:** the kernel logged undervoltage 28 times by the end of the probes
  (first 7 s after boot, then during the install, build and probes);
  `get_throttled` reads `0x50000` (undervoltage and throttling have
  occurred, neither active at the time). The Pi's 5 V input read 4.88 V under
  a light load. The supply is a USB power bank. A dip can drop the USB
  devices, which the sweep and `vehicle_link` see as a stall and stop the car
  (safe, but the run is lost). The throttle flags are recorded with each
  probe from here on.
- **Build speed (user question).** Building on a faster machine was
  discussed and not adopted: emulation is slower than the Pi, a
  cross-compiler must match the Pi container's library versions exactly,
  and most of the 16 min was the one-time apt install. Cheaper fixes for
  later: `-j4` and two parallel package jobs on the 8 GB Pi, `ccache`, building
  only changed packages, keeping `BUILD_TESTING` the same between builds,
  and a supply that doesn't throttle. An arm64 GitHub Actions build stays an
  option for Increment 3 if builds still slow work down.

## F3 usb_cam pinned on 2026-12-10 (`39f4d6a`)

A Sonnet implementer made the T7 camera fix permanent. Not pushed: the Pi
already runs the same build from a hand clone in `ros2_ws/src/external`.

- `ros2_ws/rplidar.repos` is renamed `ros2_ws/pi-drivers.repos` and also pins
  `usb_cam` at upstream `501af3d4` (0.8.1 plus the one-line timestamp fix).
- `scripts/pi-setup.sh` imports that file on every run and fails its check
  list if `usb_cam` resolves to `/opt/ros/jazzy` (the buggy apt build).
- Tests first: 3 new `test_pi_scripts.py` cases failed, then passed;
  incremental `uamc_bringup`: 1241 tests, 0 failures. The camera research
  note records the bug and the pin.
- Open: the import runs after `rosdep install`, so on a fresh Pi `rosdep`
  doesn't see the source `usb_cam`'s own dependencies on the first run (the
  apt package pulls most of them in).

## T8 bench attempt on 2026-12-10: no drive power

Car on a box, wheels lifted. The user released the cutoff and ran
`actuator_sweep bench --out ~/a6phys/bench1.jsonl`.

- **Host side worked.** The recording has the `READY,UAMC,2,DRIVE` banner,
  1,491 `cmd` records (20 Hz resend), `imu` and `wheel` records throughout,
  and `end` `completed` ("plan completed").
- **Nothing moved.** The encoder read 0 for the whole run. The user heard no
  ESC beep, and the front wheels turned freely by hand (servo unpowered).
  The user said the cutoff has never visibly done anything.
- **Firmware ruled out.** The pre-v1 firmware is the extensionless file
  `ESP servo control` in `iamepic24/dinoco-autonomous-car` (it was missed by
  a file-extension search at first). It uses the same pins (steering GPIO 18,
  ESC GPIO 19), the same ESP32Servo calls (`setPeriodHertz(50)`,
  `attach(pin, 500, 2500)`), the same 1500 ± 400 µs and 1500 ± 300 µs
  mapping and a 300 ms watchdog. Ours answered with `READY`, not
  `FAULT,UAMC,2,PWM_ATTACH`, so the attach succeeded. The I²C sensors use
  GPIO 21/22. The user built ours in Arduino IDE on Windows with ESP32Servo
  installed from the library manager.
- **The car's power path, from the user's video (frames reviewed, not
  committed):**
  - ESC: the stock MJX **"Sensored 45A ESC"**, under the Pi's case. The car is
    an MJX Hyper Go H12Y+ ([sensor commissioning](2026-12-08-sensor-commissioning.md)).
  - Drive battery: a **2S 18650 pack** strapped with velcro under the ESP32
    (label partly read: "Item No: 18650…", "Nominal Capacity: 2…"). Its
    thick lead ends in a red T-plug (grey boot); its 3-pin white JST-XH
    balance plug is marked "2S".
  - Path: battery → T-plug → cutoff (red mushroom) → T-plug → ESC. The user
    confirmed both T-plugs are fully mated.
  - The ESC powers the steering servo (BEC), so the cutoff switches off the
    motor and the steering together. It doesn't power the Pi (USB power
    bank), the ESP32 (USB from the Pi), the LiDAR or the camera.
- **Most likely cause: the drive battery is flat.** The car last drove in
  November; a pack left connected to the ESC drains over weeks. Not yet
  verified: there is no multimeter, and the balance charger was not
  available (expected within a few hours). Other candidates if a charged
  pack still gives nothing:
  - an ESC power button or switch (a round red-and-white part on the ESC's
    front, below its label, was seen and not yet tried);
  - the cutoff wired to the wrong contact block (green blocks close when
    pressed, red ones open).
- **Rough battery life** (assumed 2000 mAh): 40–90 min of driving at
  practice speed; about a day powered idle; weeks plugged in with the cutoff
  pressed; months unplugged. **New rule for the runbook:** unplug the
  battery's T-plug whenever the car is put away.
- **Next:** charge the pack with a 2S balance charger (JST-XH), then T8 from
  step 1.

## T9 first attempt on 2026-12-10: hand-drawn board

- The 35 × 30 cm board fits no single sheet (A3 is 29.7 cm wide). A
  four-page A4 print file was made: pieces A–D, landscape, 5 cm squares,
  inner-edge cut ticks and a 10 cm scale bar per page, checked to tile into
  one continuous 7 × 6 board. It isn't committed (generated in the worktree's
  untracked `.scratch-car/`; a copy is in the user's Windows Downloads).
- The user had no printer and drew the board in pencil. `camera_capture`
  saved 4 photos (`~/a6phys/cal1` in the container); all were `board NOT
  found`. Offline, OpenCV's exhaustive sector search found the full 5 × 6
  inner corners in 1 of the 4 and only partial grids in the rest. Causes:
  light-grey pencil squares, no white margin (the outer squares meet the
  paper edge), and a bent sheet with a tape band across the middle. Bending
  would also bias the calibration, so a detector change isn't the fix.
- **Plan:** a solid black board. For the lens photos (intrinsics) the square
  size doesn't matter, so a full-screen board on the laptop
  (`calibration-board-screen.png`, 1920 × 1080, 7 × 6 squares, detector
  self-check passed) can be used into a new folder `cal2`. The two floor
  photos for the mount need the real 5 cm board: printed, or the drawn one
  inked solid black, flat on cardboard, with a 2–3 cm white margin and
  measured (7 squares 35.0 cm, 6 squares 30.0 cm).
- **Temporary preview:** `ros-jazzy-web-video-server` 3.1.0 was installed
  in the `uamc-jazzy` container (not in the repo) and runs on port 8080
  (`/stream_viewer?topic=/camera/image_raw`) so the user can aim the camera
  from a browser. Remove it (`apt-get remove`) after T9.

## Bookkeeping after Phase A on 2026-12-10

At the user's request, the pre-Increment 3 plan was updated without waiting
for the close:

- its task tables show U4 and A6-phys as open, with the Phase B state;
- a status note says the plan stays open and **doesn't block Increment 3**,
  whose software can be built and verified in simulation and replay. What
  Increment 3 can't claim is on-car evidence until A6-phys closes;
- the grouped overview (G1–G7) and the detailed items are ticked or annotated
  with Phase A's commits, and the new items from A6-phys are added.

The close (evidence page, merge, Increment 3 packet) still follows T12.
