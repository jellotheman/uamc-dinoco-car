# A6-sim Regulated Pure Pursuit evidence

On 2026-12-10, A6-sim from the
[pre-Increment 3 plan](../development/plans/2026-12-06-pre-increment-03-physical-navigation.md)
finished on branch `A6-sim`. The review fixes end at `030dfe6`, and the branch was merged
into `v2` after it. This page holds the result: what was built, the benchmark, the gates and
what the simulation cannot show. It also explains, in plain terms, what changes for someone
who launches the practice sim. The choices, research facts and the findings log for each
ticket are in the
[A6-sim decisions page](2026-12-09-a6-sim-rpp-decisions.md), and the plan is
[A6-sim RPP](../development/plans/2026-12-09-a6-sim-rpp.md).

None of this is physical evidence. The car did not run, and A6-phys is a separate task.

## What was built

- **A tracker seam (`uamc_tracking::Tracker`).** "Tracker" here means the code that turns a
  path into a steering angle. Mission now asks an interface for steering instead of calling
  `lane_steering` directly, so any tracker can be loaded by name. Pure pursuit
  (`PurePursuitTracker`, the old `lane_steering`) is one implementation. The other is
  `uamc_tracking_nav2/Nav2ControllerTracker`, which hosts **any** Nav2 controller plugin
  (`nav2_core::Controller`) inside mission's process. RPP is the first; MPPI or another
  Nav2 controller would be a new entry in `trackers.yaml` with no new C++.
- **Unchanged authority path.** Mission is still the only `/drive/request` publisher,
  `motion_authority` is unchanged, and mission's speed policy is unchanged. A tracker supplies
  steering only. Its curvature becomes steering through one function:
  δ = atan(wheelbase × curvature), clamped to `max_steering`.
- **A lane reference adapter.** It turns the lane path seen by the camera into the `odom`
  frame at the image's time, so an odometry-based tracker such as RPP can follow it.
- **Separate selection for the lane and the Basic bypass.** The bypass is the move out of the
  lane around the obstacle and back. The classes were renamed `BypassReference` and
  `BypassGeometry` so the Grand Finale overtake can reuse them.
- **Sim-only odometry error.** `odom_error:=car_like` makes the simulated odometry wrong in the
  way the A4 hand measurements showed the car's to be.
- **Benchmark tooling.** `tracker_benchmark`, `scripts/benchmark-trackers.sh`, and
  `test-sim.sh --tracker / --bypass-tracker / --odom-error`.
- **Heat-neutral names** (T7b). Examples: `DriveLimits`, `observe_course_marks`, "Course
  marking view".

## Benchmark

Nominal runs, n = 3 for each cell. Values are the mean ± the sample standard deviation.
Lengths are in mm, time is in s, and "Odom end" is the final odometry position error against
truth. Full table: the T6 entry of the decisions page. Evidence:
`~/uamc-evidence/2026-12-10-a6-sim-benchmark/` (one JSON per run and `comparison.md`; no bags
are committed).

| Suite | Tracker | Odom | XTE RMS | XTE max | Min lane margin | Steer jerk RMS (rad/s²) | Odom end |
| --- | --- | --- | --- | --- | --- | --- | --- |
| qual | lane_steering | clean | 7.6 | 16.5 | 2.9 | 1.24 | 0 |
| qual | rpp | clean | 7.6 | 16.1 | 3.5 | 0.55 | 0 |
| qual | lane_steering | car_like | 7.6 | 16.4 | 2.9 | 1.26 | 31.9 |
| qual | rpp | car_like | 7.6 | 16.0 | 3.5 | 0.54 | 31.9 |
| basic | lane_steering | clean | 1.4 | 4.8 | 30.9 | 5.12 | 0 |
| basic | rpp | clean | 1.4 | 4.8 | 30.8 | 5.11 | 0 |
| basic | lane_steering | car_like | 1.4 | 4.8 | 30.9 | 5.12 | 255.5 |
| basic | rpp | car_like | 1.4 | 4.8 | 30.8 | 5.09 | 258.3 |

- **Tracking is the same.** RPP follows the lane as closely as `lane_steering` on both courses.
  All 10 Qualification and Basic cases pass with each tracker.
- **RPP steers more smoothly on the Qualification arc.** Its steering jerk is 2.3 times lower,
  and its lane margin is about 0.6 mm wider. On the straight Basic course the two are equal.
- **The bypass is a tie.** Over three runs each, `rpp` / `rpp` and `lane_steering` /
  `lane_steering` complete it in the same time, and their steering rate and jerk are within 2 %.
- **No steering saturated** in any run.
- **Car-like odometry did not change tracking.** It drifts 32 mm over the 4 m Qualification
  run and 255 mm over the 5.5 m Basic run. The tracker follows the lane at the image's time,
  so a slow drift of `odom` does not reach the lane error. The courses are too gentle to show
  the 13 % tight-turn shortfall.
- **The default stays `lane_steering`.** The benchmark gives no tracking reason to switch, and
  only a modest reason on smoothness. Switching is the user's decision, and A6-phys should
  repeat the comparison on the car.

## Code review

An Opus code review (Standards and Spec) found eight standards issues and three spec issues.
All were accepted except S4, a duplicate yaw helper. The important ones were:

- **The lane steering hold was too broad.** After one tracker failure, it could keep steering
  on a lane that had gone stale. It now applies only when this tick's tracker call failed on a
  lane that is current and valid (`c225f7d`).
- **The startup hold had no end.** Basic now faults with the tracker's reason if the tracker
  has not steered within `tracker_startup_hold_s`, which defaults to 10 s (`c225f7d`). A run no
  longer inherits the previous run's failure reason.

The other fixes are `524207b`, `66fa113`, `e3545b9`, `6e83361` and `42da844`. Details are in
the review entry of the decisions page.

## Gates

These are the final gates on the review fixes, each a clean build unless noted.

| Gate | What it checks | Result |
| --- | --- | --- |
| `./scripts/test-ros.sh` | Builds every package from clean and runs every unit, integration and launch test: tracker maths, the Nav2 host, the hold and deadline rules, launch argument validation, the benchmark script and more | 964 tests, 0 failures |
| `./scripts/test-replay.sh` | A recorded run still plays back and decodes, since `session.json` gained fields | Passed |
| `./scripts/test-sim.sh quick` | One Qualification and one Basic nominal drive in Gazebo, scored from the recording | 2 of 2 |
| `./scripts/test-sim.sh qual` | Qualification nominal, operator stop, adjacent obstacle and input loss | 4 of 4 |
| `./scripts/test-sim.sh qual --tracker rpp` | The same with RPP steering | 4 of 4 |
| `./scripts/test-sim.sh basic` | Basic nominal, uncertain, withheld, prohibited, blocked and stale | 6 of 6, after reruns (see below) |
| `./scripts/test-sim.sh basic --tracker rpp --bypass-tracker rpp` | The same with RPP steering the lane and the bypass | 6 of 6, on the second run |

**Flakes.** Along the way, some sim runs failed and then passed on rerun:

- **`stale` scorer mismatch.** The scorer compares `result_s` for exact equality
  (14.475999… against 14.476).
- **Costmap crash at exit.** The A5 `nav2_costmap_2d` SIGSEGV at shutdown hit one run.
- **`stale` attribution race.** A timing race in the `stale` case's fault attribution.
- **Lane-staleness faults under load.** One run's `uncertain`, `blocked` and `stale` cases
  faulted on lane staleness under load, raised by the unchanged `motion_authority`.

None is in code that A6-sim changed in the default path. The comparison with `v2` is in
[Baseline on v2](#baseline-on-v2) below.

## Baseline on v2

To check whether the flakes come from A6-sim, the default `./scripts/test-sim.sh basic`
was run three times on `v2` (`33a89b8`) and three times on `A6-sim` (`030dfe6`). Both used
incremental installs, ran one after the other on the same machine, and used domain 108.

| Branch | Cases passed | Failures |
| --- | --- | --- |
| `v2` | 17 of 18 | `uncertain`: "Unproven healthy same-run hold during stop_intersection", the scorer hold-boundary bug that A6-sim fixed in `d9769d4` |
| `A6-sim` | 18 of 18 | none |

No lane-staleness fault appeared on either branch. A6-sim's default path does not create the
transform listener (`practice_mission.cpp` makes one only for an odom-frame tracker), so it
adds no `/tf` load. The lane-staleness faults seen once during the review gates are therefore
best explained by machine load, not by A6-sim, though six runs cannot prove a low base rate.
Evidence: `v2-baseline-ev-*` and `a6-baseline-ev-*` in the session scratchpad (not kept).

## What the simulation cannot show

- **Wheel slip, the car's real odometry and the forward-dipping scan plane.** The car-like
  preset fits the A4 measurements, but it is not slip.
- **Tight turns.** The Qualification arc has a 1.5 m radius and Basic is straight, so the
  turning radius and the steering limit stay open for A6-phys.
- **Real timing.** The 50 ms transform lead tolerance and the hold rules were tuned on sim
  timing; the Pi's timing is different.
- **`odometry_trusted`.** It is always true in the sim. A6-phys must feed it from the sensor
  bridge's diagnostics.

## For the operator: what changes in practice

### Launching the Basic practice sim with the defaults

```bash
ros2 launch uamc_bringup practice.launch.py task:=basic_heat
```

**Nothing visible changes.** The defaults are `tracker:=lane_steering`,
`bypass_tracker:=lane_steering` and `odom_error:=none`, and they drive with exactly the same
steering code as before, now called through the seam. The sim runs are identical to before to
within wall-clock jitter (the nominal score matched the earlier baseline to about 1 mm and a
few hundredths of a second). In detail:

- **Gazebo** runs as a server only (`gz sim -s` in `practice_sim.launch.py`), so it opens no
  window, as before. The world, car, obstacle and path are unchanged.
- **Operator view.** The window and its buttons are the same. One wording change: the
  perception status that said "Basic marking view …" now says "Course marking view …".
- **RViz.** The project's launches do not start RViz, and A6-sim added no RViz display.
- **Evidence directory.** `session.json` now also records `trackers` (`lane` and `bypass`,
  each with the selection and the entry that ran) and `odom_error`. The launch prints and
  validates the new arguments. An unknown name stops the launch before anything starts.

### Choosing RPP or car-like odometry by hand

```bash
ros2 launch uamc_bringup practice.launch.py task:=basic_heat tracker:=rpp
ros2 launch uamc_bringup practice.launch.py task:=basic_heat tracker:=rpp bypass_tracker:=rpp
ros2 launch uamc_bringup practice.launch.py task:=basic_heat odom_error:=car_like
```

- **`tracker:=rpp`** steers the lane following with Nav2 Regulated Pure Pursuit.
  - At start-up, the car waits a fraction of a second longer, because the RPP host brings up
    its (empty) costmap. Mission shows "Cannot track: … costmap not ready" for two or three
    ticks.
  - The drive looks the same as the default.
  - The bypass still uses pure pursuit unless `bypass_tracker:=rpp` is also given.
  - Two extra nodes appear in `ros2 node list`: `/tracker/lane` and `/tracker/lane_costmap`
    (and `/tracker/bypass*` for the bypass).
- **`odom_error:=car_like`** makes the simulated odometry under-report tight turns and read
  the yaw rate 6.5 % low with a small bias.
  - The car drives the course the same way.
  - The `odom` frame drifts from the true pose: about 0.25 m by the end of Basic.
  - Only tools that compare `odom` with truth see the drift, such as `tracker_benchmark`.
  - The setting is sim-only. The physical launch has no such argument.
- **Scripted runs.** `./scripts/test-sim.sh basic --tracker rpp --bypass-tracker rpp
  --odom-error car_like` runs the scored cases with any combination. It opens no window:
  `basic_smoke` always passes `headless:=true`, so there is no operator view, and neither
  Gazebo nor the scripts start RViz. To watch a run, use `practice.launch.py` with the same
  arguments.
  `./scripts/benchmark-trackers.sh` produces the comparison table.

## Follow-ups

These are recorded as carried-forward items in the pre-Increment 3 plan:

- **A6-phys:**
  - repeat the comparison on the car;
  - feed `odometry_trusted` from the bridge diagnostics;
  - set a physical steering limit and a measured turning radius.
- **Grand Finale overtaking** reuses `BypassReference` and the bypass tracker selection.
- **A generic task-state interface** for Intermediate.
- **The scorer's float-equality and `stale` attribution flakes.**
- **S4: the duplicate yaw helpers.**
