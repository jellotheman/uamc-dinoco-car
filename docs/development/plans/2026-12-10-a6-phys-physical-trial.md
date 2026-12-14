# A6-phys supervised physical trial plan

2026-12-10. Implementation plan for task **A6-phys** of the
[pre-Increment 3 plan](2026-12-06-pre-increment-03-physical-navigation.md),
based on `v2` at `3d07578`. Integration branch: `A6-phys`, in the worktree
`/home/sreer/projects/uamc-a6-phys`. Decisions and their reasons are in the
[A6-phys decisions page](../../wiki/2026-12-10-a6-phys-decisions.md).
Orchestrated with the `chief-of-staff` skill: one Sonnet implementer
subagent per ticket, one after another, test first; then an Opus review with
the `code-review` skill.

**Status on 2026-12-10.** Phase A (T1–T6, the review, fixes F1 and F2) is
done and its gates passed. Phase B: T7 is done; T8 is blocked because the drive
battery is flat; T9 has started; T10–T12 wait for T8. The plan stays open; see
the pre-Increment 3 plan's
[status note](2026-12-06-pre-increment-03-physical-navigation.md#status-on-2026-12-10-open-and-not-blocking-increment-3).

**Update 2026-12-14:** T8 passed and T10 steering was re-measured at the ±750 µs
firmware span (`907a089` and [wiki](../../wiki/2026-12-14-steering-recalibration-750us.md)):
0.485 m left / 0.470 m right (0.446 rad / 0.486 m symmetric), speed cap 0.17 m/s. A provisional simulator-FOV
camera model is supplied for T11 with the existing hand-measured mount. The current [T11 runbook](../../guides/car-commissioning.md#t11--qualification-on-the-track)
contains the shell run-control and track procedure. T11 and T12 remain physical
trials, not yet verified by this change.

The tickets come in two phases, at the user's request:

- **Phase A (T1–T6): no car.** Everything that can be built, tested and
  reviewed on WSL. It ends with the code review, its fixes and clean gates.
  Work then **stops** until the user is back at the car.
- **Phase B (T7–T12): the car on and the user at it.** Each ticket has
  step-by-step instructions with mistakes, recovery, measurements and a
  summary table, written for one person with a tape measure.

## Problem

A6-phys is the first time the car drives itself. The sensors, EKF and costmap
work on the car (A3–A5), and RPP works in the sim (A6-sim). What's missing:

- **The camera has never fed ROS on the car.** Lane perception steers from it,
  but the physical launch has no camera driver, no camera calibration
  (`camera_info`) and no camera mount on `/tf_static`. The only mount figures
  are hand estimates: 235 mm ahead of the rear axle, 205 mm above the floor,
  tilted down 15–30° by eye
  ([vehicle inspection](../../reference/dinoco-vehicle-inspection.md)).
- **There is no actuator calibration.** The A2 adapter refuses to start
  without a measured steering and throttle table. The pre-v1 team's run logs
  give only command ranges (see the decisions page, D7).
- **Two programs want the ESP32's one serial port.** The A3 sensor bridge
  owns it with the sensors-only firmware; the A2 adapter wants the drive
  firmware. The drive firmware also streams the sensors, so this is a
  host-side merge.
- **Nothing tells `motion_authority` the car has stopped.** It needs
  `/feedback/motion` to allow a start, and nothing publishes it on the car.
- **No physical mode in `practice.launch.py`.** The session, operator view,
  recorder and authority path only exist for the simulator.
- **The tracker trusts odometry blindly.** `TrackerState::odometry_trusted`
  is always true; on the car it must follow the sensor bridge's health.
- **No bench test has run (U4).** Cutoff, steering sign, neutral on command
  expiry and the serial link are unverified.

## Scope

- **In:** Qualification on the car: lane following on a taped course,
  stopping for a stationary obstacle, measured standstill. Both trackers
  (`lane_steering` and `rpp`). The open A6-phys and U4 items in the
  pre-Increment 3 plan.
- **Out, moved to Increment 3 (D8):** Basic on the car. The real track marks
  stop lines and crosswalks in white; the sim's blue, green and magenta marks
  are rehearsal labels, so physical Basic needs white-mark perception, which
  Increment 3 builds for intersections anyway.
- **Out:** traffic lights, signs, routing, parking, MPC.

## The course (user, 2026-12-10)

The team is building the 6 × 6 m practice track, but it isn't available. The
user will tape a course on a dark sheet, blanket or cardboard held flat, with
near-white tape. The geometry comes from the
[TechFest reference](../../reference/techfest-racetrack.md):

- two lines with **37 cm between their centres** (35 cm clear plus 2 cm
  paint). Lane perception accepts paint 9–60 mm wide and pair spacing
  0.295–0.51 m, so 48 mm box tape works; thinner is closer to the real track;
- a straight of about 1.5–2 m, then if space allows a curve on the track's
  tightest radius: **0.665 m** to the lane centre (the inner line at 0.48 m,
  the outer at 0.85 m);
- an obstacle about 16 cm tall (the obstacle cars use the stock 160 mm body).

Computed on 2026-12-10 for this course: following the 0.665 m curve needs
0.336 rad (19°) of steering; the car's limit is 0.515 rad. With the rear axle
on the lane centre, the front outer corner sweeps to 0.817 m against the outer
paint edge at 0.84 m, a 2.3 cm margin. The LiDAR's forward-dipping plane
(A5) sees a 16 cm object from about 0.17 m to about 2 m ahead.

## Tickets

### Phase A: no car

| # | Ticket | Delivers | Tests first |
| --- | --- | --- | --- |
| **T1** | Research | Camera driver choice (`usb_cam` 0.8.1 vs `v4l2_camera` 0.7.3: MJPEG decode, timestamp source, `camera_info_url`, CPU on a Pi 5); offline camera calibration path (`camera_calibration` 5.0.13 tarfile mode vs OpenCV); ESC arming and neutral behaviour of hobby ESCs. Recorded in the decisions page and, if durable, `docs/reference/`. | n/a |
| **T2** | One serial owner (`vehicle_link`) | One node owns the ESP32 port. The A2 serial transport owns the port and forwards `I1`/`W1` telemetry lines to the A3 bridge core; the A2 adapter core drives. Accepts the `LEGACY_PWM` banner in drive mode; the sensors-only mode and `physical_sensors.launch.py` keep working. Publishes `/feedback/motion` from the encoder (D2). | PTY end-to-end: telemetry and drive frames interleaved; banner rules; standstill from wheel frames; stale wheel stream gives `valid: false`. |
| **T3** | Odometry trust | Mission derives `odometry_trusted` from the bridge's `imu topic status` and `wheel topic status` diagnostics when configured for the car; the sim keeps it true. Stale or missing diagnostics distrust. | Mission unit tests for each diagnostic level and age. |
| **T4** | Camera on the car | Camera driver in the physical profile and launch (stable `/dev/v4l/by-id` path, 640 × 480 MJPEG); camera mount in the profile and on `/tf_static`; `camera_info` from a calibration file. Two offline tools: intrinsics from images of the TechFest start board (7 × 6 squares of 5 cm, 6 × 5 inner corners), and the camera mount from one image of that board lying on the floor at a taped position. Perception's physical parameters (rear-axle height 0.042 m). | Tools on synthetic images rendered from a known camera; the profile loader rejects a missing or mismatched calibration. |
| **T5** | Actuator sweep and limits | A supervised `actuator_sweep` tool that sends capped raw `S,` frames and records the encoder and gyro at the same time. It writes the A2 calibration file: throttle → speed from straight runs, steering → angle from curvature (gyro yaw rate × 1.07 over encoder speed, then atan(L·κ)). Physical steering limit 0.515 rad, RPP minimum radius 0.410 m in a physical tracker entry. | Fitting and file writing on recorded fixtures; caps, abort and timeout on a PTY; the writer's output passes the A2 loader. |
| **T6** | Physical launch | `practice.launch.py environment:=physical task:=qualification`: the sensor graph, `vehicle_link`, camera, the A5 costmap (recorded, not steering), mission, authority bound to `/physical/backend`, operator view and recorder. `session.json` records the environment. It refuses to start without the actuator and camera calibration files, and refuses `task:=basic_heat` on the car. Also a Pi setup script (rosdep including the Nav2 controller packages and the camera driver) and an on-car probe script. | Launch tests on the assembled graph, argument validation and refusals. |
| **Review** | Opus `code-review` of `v2..A6-phys`, fixes, then clean gates | `test-ros`, `test-sim quick`, `qual`, `basic` (mission changed), `test-replay` (session fields). `test-firmware` only if firmware changes (none planned). | |

**Stop here.** Report Phase A to the user, and ask before pushing `A6-phys` to
`origin` for the Pi (the only way code reaches the car).

### Phase B: the car and the user

Order matters: nothing moves the wheels until T8 passes, and nothing drives
on the ground until T8 passes **and** the user agrees.

| # | Ticket | Car state | What happens |
| --- | --- | --- | --- |
| **T7** | Pi setup | On, drive power isolated | `git pull`, rosdep (adds the Nav2 controller packages and the camera driver), build, a sensors-only smoke run. The user reflashes the drive firmware (`UAMC_ENABLE_LEGACY_PWM=1`) in Arduino IDE; `vehicle_link` checks the sensor streams still arrive with it. |
| **T8** | U4 restrained bench | Wheels lifted, cutoff tested first | Cutoff stops the wheels; steering sign at small commands; neutral when commands stop (process killed, cable pulled, 300 ms watchdog); serial check. Closes U4 and the A2 bench gates. |
| **T9** | Camera calibration | Drive power off | About 20 photos of the printed start board at different angles, then one with the board flat on the floor at a taped spot. Offline intrinsics and mount; compare with the hand estimates. |
| **T10** | Actuator sweep | On the ground, the user beside it with the cutoff | Throttle steps straight, then steering steps in slow circles. Writes the calibration file; full lock is checked against the hand-measured 0.341 m and 0.410 m. |
| **T11** | Qualification with `lane_steering` | Taped course | Static lane check first (perception on the course, car still). Then slow runs, then the obstacle stop and standstill. Recorded: lane margin, stop clearance, timing on the Pi, CPU, encoder in turns and heading closure (G4). |
| **T12** | RPP on the car | Taped course | The same runs with `tracker:=rpp`; the comparison and the default tracker choice (the user decides). Then close the plan (below). |

## Closing

After T12: the wiki evidence page, tick A6-phys and U4, update the
carried-forward items (grouped overview and detail), merge `--no-ff` into `v2`,
remove the worktree and branch. Then follow
[Closing this plan](2026-12-06-pre-increment-03-physical-navigation.md#closing-this-plan):
move the open items into the Increment 3 plan and build its context packet,
after asking the user about the reading tiers.

## Safety rules for this task

- Drive power stays isolated and the cutoff engaged until T8 passes.
- `actuator_sweep` never runs with mission or authority, caps throttle at the
  legacy runs' upper range (0.45), stops on Enter, Ctrl-C or a telemetry stall,
  and relies on the firmware's 300 ms watchdog as the backstop.
- Ask before every push. A push of `A6-phys` is the only way code reaches the
  Pi.
- Never write a password, credential or SSH detail into any file.
