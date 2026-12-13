# Getting simulation failures sooner: Intermediate nominal, 2026-12-13

Research record, 2026-12-13, branch `inc3-stage-c` at `8e184ed`. Four
`./scripts/test-sim.sh intermediate --cases nominal` runs of ticket T12 each
took about four minutes and ended in a scoring failure. This page records
where those minutes go, which cheaper layer would have caught each failure, and
a ladder of checks to run before the next sim. Nothing here is physical
evidence. No sim, build or test was started to write it: the only things run
were the offline scorer and read-only bag analysis on run 4's recording.

Code claims cite `8e184ed`. The working tree at that time also carried
uncommitted edits to `uamc_bringup` (`route_events.py`, `score_intermediate`,
`test_route_events.py`) and `uamc_mission` (`route_bypass`, `route_obstruction`,
`test_route_bypass.cpp`), the "WIP" of the
[stage C part 2 handoff](../development/handoffs/2026-12-13-increment-03-stage-c-part-02.md).
Where a claim depends on that WIP it says so. The installed scorer in
`~/.cache/uamc-ros-ws/80996c0f3f14/install` was byte-identical to the working
tree's (`diff -q`, 2026-12-13).

## Answers in brief

1. **The run is wall-paced driving.** 225 of 251 s are the car moving along a
   30.49 m route at 0.16 m/s; only 3.0 s of the 221 s of sim time is standing
   still. Start-up, teardown and scoring are 26 s. Nothing in the sim can be
   shortened without a shorter route or a faster car, and a faster sim is ruled
   out (see "What cannot change").
2. **Most of the failures seen could have been found without Gazebo.**
   Re-running the scorer on run 4's saved recording took 7 s and showed that
   the WIP scorer already fixes 4 of the 6 failed items (the bus lane, both stop
   lines, `cw_east_road`). The two items left are driving behaviour.
3. **A cheaper sim is possible but has to be built.** The sim already starts a
   case at any overlay start and route (the parking, roundabout and signal cases
   do), so a "tail of the route" case from the bottom road would take about
   105 s of wall time instead of 251 s. It needs about 100 to 150 lines and
   one overlay start (estimate, unverified).
4. **A gate hole.** `test_route_events.py` (the scorer's stop-line,
   obstruction and bus-lane unit tests) is not registered in
   `ros2_ws/src/uamc_bringup/CMakeLists.txt`, so `test-ros.sh` has never run it
   (see "Gate hole").

## 1. Where the four minutes go

Source: run 4, `sim-intermediate-4-nominal.log`, the case's `launch.log`,
`check.json`, `score.json` and the bag, in
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-obstruction/`
(2026-12-13, 06:06 to 06:10 UTC). Wall times come from file modification times
and the epoch stamps in `launch.log`; sim times from the bag.

### Wall clock, whole case (250.9 s)

| Phase | Wall time | Basis |
| --- | --- | --- |
| Incremental build step before the case | 3.9 s (colcon) | `Summary: 14 packages finished [3.93s]`, log line 2244; nothing to rebuild |
| Smoke starts, `ros2 launch` begins | 0.4 s | case directory 06:06:19.7, launch log directory `06-06-20.126` |
| Launch description assembled, session written | 4.9 s | `session.json` written 06:06:25.0 |
| Nodes and Gazebo up, `/clock` found | 6.5 s | vehicle spawned 06:06:29.8, recorder found `/clock` 06:06:31.5 |
| Ready, Arm, Start | 4.3 s | matcher "Run started" 06:06:35.8; the sim clock moved only from 0.004 s to 0.17 s in this time |
| **Start-up total** | **16.1 s** | 06:06:19.7 to 06:06:35.8 |
| **The run** (Start to terminal result) | **225.2 s** | sim 0.17 s to 221.39 s |
| Probe waits 1 s of sim, then sends SIGINT | 1.0 s | `session_end.json` 06:10:22.0 |
| Teardown (Gazebo exits with -11 on SIGINT; launch returns 0) | 2.4 s | `check.json` 06:10:24.4 |
| Scoring (`score_intermediate`) | 6.0 s | `score.json` 06:10:30.6 |

The sim ran at a real-time factor of about 0.98: the offset between the
matcher's wall-clock "snap" log lines and the landmark events' sim stamps grew
from 6.9 s (sim 50 s) to 10.6 s (sim 170 s) and stayed there. The world file
asks for factor 1 (`practice_base.sdf` line 6).

### Sim time, by mission phase (221.2 s of sim)

From `/mission/status` in the bag. Route position `s` of each landmark is from
`course_view.json`.

| Phases | Sim s | Duration | What is happening |
| --- | --- | --- | --- |
| approach_crosswalk, approach_signal, approach_roundabout | 0.17 to 50.05 | 49.9 s | South crosswalk `cw_junction_south` (s 1.04), signal line (s 1.41), road to the ring entry (s 8.22) |
| approach_stop_line | 50.05 to 108.26 | 58.2 s | The ring and the road back to the north junction line `sl_junction_north` (s 17.68) |
| waiting_stop_line, approach | 108.29 to 111.39 | 3.1 s | The stop at the north line (0.06 s as a mission phase) and a 3 s creep |
| approach_crosswalk | 111.42 to 129.65 | 18.2 s | To `cw_east_road` (s 20.45) |
| approach_stop_line, waiting, approach | 129.68 to 147.68 | 18.0 s | To `sl_bottom_road` (s 23.13) and its stop |
| approach_stretch, watch, approach_obstruction, wait_bypass | 147.71 to 157.91 | 10.2 s | Obstruction stretch begins at s 23.65 |
| bypass | 157.94 to 183.87 | 25.9 s | The 2.55 m bypass at reduced speed |
| approach_bay | 183.93 to 202.89 | 19.0 s | Bays at s 27.45 to 30.1 |
| positioning, reversing_into_bay, parked | 202.92 to 221.36 | 18.4 s | The reverse manoeuvre |
| completed | 221.39 to 222.41 | 1.0 s | The probe's wait |

Waiting is small. Measured from `/sim/truth` (50 Hz): 3.0 s of the 221.2 s is
below 0.015 m/s, 166.2 s is at 0.14 m/s or more, and 52.0 s is in between
(bends, the bypass, the reverse). Four 0.5 s windows below 0.02 m/s are at sim
144.7, 157.2, 203.2 and 220.7 s (the north-line stop at 108 s is shorter). The forward-driving floor is
30.49 m / 0.16 m/s = 190.6 s.

When each scoring failure of run 4 became knowable in the bag: the north stop
line at sim 113 s, `cw_east_road` at 131 s, the bottom-road stop line at
150 s, the bypass return at 184 s, and the bay contact at 221 s. An early
abort on the first failure would save at most about half a run and often
nothing, so it is not recommended (judgement, from these times).

## 2. What can be checked without Gazebo

### The offline rescore (exists, needs no build)

`score_intermediate` takes a closed recording directory and the probe's
`check.json`. It reads the bag with `rosbag2_py` and needs the course scene,
which `recorded_course_scene` takes from the recording's own
`course_view.json`, so scoring does not depend on what is installed
(`scorer_core.py` lines 181 to 268 at `8e184ed`). It does need a ROS
environment with an install that provides `uamc_interfaces` (and
`uamc_course` for an old recording without `course_view.json`). It does not
need the install to hold the scorer you are editing: the source package can go
first on `PYTHONPATH`.

Verified 2026-12-13 on run 4's bag (168 MB, 299,378 messages):

```bash
EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-obstruction/intermediate/intermediate/nominal
(unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
 source /opt/ros/jazzy/setup.bash
 source ~/.cache/uamc-ros-ws/<hash>/install/local_setup.bash   # any current install
 export PYTHONPATH=$PWD/ros2_ws/src/uamc_bringup:$PYTHONPATH  # the scorer from source, no rebuild
 python3 ros2_ws/src/uamc_bringup/scripts/score_intermediate \
   $EVID/<timestamp>-<id> --probe $EVID/check.json > /tmp/rescore.json)
```

It took 7.0 s from source and 6.5 s with the installed script; the two reports
were byte-identical. The `PYTHONPATH` must be prepended, not replaced: setting
it alone hides `ament_index_python` and fails with `ModuleNotFoundError`. Do
not write the report into the evidence directory unless you mean to replace
`score.json`.

Result on run 4 with the WIP scorer: the recording's original verdict listed
six failed items; the rescore fails two.

| Item | Original (`score.json`, committed scorer) | Rescore (WIP scorer) |
| --- | --- | --- |
| `never_on_bus_lane` | fail | pass |
| `stood_still_before_line` at `sl_junction_north` and `sl_bottom_road` | fail | pass |
| `cw_east_road` `no_standstill_before_entry` | fail | pass |
| `z_bypass_bottom_road` `returned_to_route` (return offset 0.138 m) | fail | fail, same value |
| `bay_s2` `no_contact_with_parked_cars` (0.025 m) | fail | fail, same value |

So a scorer-only fix is confirmable in 7 s. A fix to the car's behaviour is
not: the bag holds what the old behaviour did.

`scripts/test-scorer-compat.sh` is not a substitute. It compares
`score_basic` and `score_practice` over frozen S6/S7 bags and says it is for
those scorers only. The testing guide does not document the rescore recipe
above (no "rescore" in `docs/guides/testing.md` at `8e184ed`).

### What the bag also shows, by analysis (run 4 only)

Read-only analysis of `/sim/truth` against the planned route's path points
(scripts kept in the session scratchpad only; they are 20 lines each on
`scorer_core.open_recording` and `route_events.route_lateral`). Signed lateral
offset `d`, left positive:

- **The 0.05 m return tolerance is below the car's own tracking noise.** On
  the straight bottom road before the obstacle, s 22.0 to 23.5, `|d|` reaches
  0.066 m (mean 0.032 m); at s 0.5 to 1.0 it reaches 0.052 m
  (`RETURN_TOLERANCE_M = 0.05` in `score_intermediate`).
- **The car crosses the line and keeps going left.** It crosses `d = 0` at sim
  179.5 s and is at about `d = +0.06` when the mission declares
  `lane_returned` (183.9 s). The mission's own alignment limit is 0.03 m
  lateral (`aligned_lateral_m`, `route_obstruction.hpp`), measured against the
  line as held in odometry, so the mission's measure and the truth differ at
  that moment (cause not investigated).
- **The scorer's return window overlaps the bay approach.** The window is
  `obstacle_s + 1.95` to the stretch end, s 26.95 to 27.45. The mission was in
  `approach_bay` from 183.93 s (s about 26.8), and `d` grows from +0.069 to +0.157
  over s 26.95 to 28.05. The reported 0.138 m is therefore mostly the bay
  approach, which may be a deliberate pre-position for the reverse manoeuvre
  (`parking_plan.hpp` describes a start offset from the bay's centre line); I
  did not verify whether it is. This points at the scorer window and tolerance,
  not only at the bypass.

### Failure classes and the cheaper layer for each

| Failure seen | Cheaper layer that finds it | Exists at `8e184ed`? | Size to build |
| --- | --- | --- | --- |
| Scorer geometry: bus-lane strip along edge 1068 overlapped the route's own junction path (run 4) | (a) rescore of any recorded bag; (b) unit test on a synthetic recording; (c) route geometry against the bus polygon | (a) yes. (b) yes, in `test_route_events.py`, not registered. (c) no | (c) about 30 lines of Python on `course_view.json`: no planned-route footprint point in a `bus_only` polygon |
| Scorer timing window: 0.5 s stop measured as under the 0.45 s dwell (`standstill_runs`, run 4) | (a) rescore; (b) test at the real 50 Hz truth rate | (a) yes. (b) the WIP test uses 30 ms truth; unregistered | none beyond registering the test; optionally a check that the scorer's dwell is below the mission's hold, about 20 lines |
| Bypass return tolerance and window (run 4, 0.138 m against 0.05 m) | (a) rescore plus a lateral-offset profile; (d) kinematic closed loop | (a) yes, shown above. (d) no | (d) about 250 to 400 lines of C++ (see below) |
| Zone coverage of the camera view (runs 1 and 2: the junction zone partly outside the view, the car waited forever) | (c) the truth observer's view model at each stop line's hold pose against the real overlay zone | Pattern only: the lamp-range check at `test_intermediate_scenarios.py:90`, and `Visibility` cases in `test_truth_observer.cpp` on hand-made scenes | about 100 to 150 lines of C++ or Python for a real-overlay check (estimate) |
| Stop-line and crosswalk placement against the organiser's drawing | (c) `test_track_paint.py`: bars, crosswalks, bays, signs and the bus-lane polygon against `Track.svg` | Yes (lines 186, 210, 229, 267 at `8e184ed`). The mirrored keep-left lines are listed as unpainted, so they are not checked against the drawing | none |
| Planner and route: no bus-only edge planned, overlay validation, handler order on the route | (b) C++ unit tests | Yes: `uamc_course` `test_course.cpp`, `test_reference.cpp`; `uamc_mission` `test_route_steps.cpp`, `test_task_runner.cpp`, `test_route_bypass.cpp` | none |
| No return after the bypass, then "Cannot plan the bay maneuver" (run 3) | (d) kinematic closed loop with the handlers | No | as above |
| Anything that needs the replay (e) | Not useful | `test-replay.sh` starts a read-only replay beside a separate disarmed live Gazebo graph and starts no mission or scorer (script usage; bringup README "Isolated replay") | not applicable |

### Mission-level loop without Gazebo (d)

What exists: `test_route_driver.cpp` drives the whole route in a bicycle-model
loop with the real graph, the real route and the pure pursuit tracker through
the reference adapter (88 lines). It has no handlers, no obstruction, no bypass
and no hold logic. `test_route_bypass.cpp` tests `RouteBypassHandler` with
hand-fed evidence per call (lines 160 to 358), and `test_bypass_tracking.cpp`
checks the bypass points through the adapter open loop. `test_task_runner.cpp`
tests handler sequencing. `RouteObstruction` takes an `rclcpp::Node`, a
`tf2_ros::Buffer` and a scan subscription, so a closed-loop test needs a node
with a synthetic `/scan` and transforms, or a refactor to separate the
geometry. Fidelity is unverified: a bicycle model has no wheel slip and none of
the sim odometry error (`odom_error:=car_like`), and the 0.14 m numbers above
come from that sim's behaviour. A loop would catch gross errors (the 0.44 m
return error before the odometry-frame fix is that kind) and the
scorer-versus-mission constant mismatches, not centimetre tolerances.

## 3. Can the sim itself be cheaper?

**Already minimal.** `gz sim -r -s --headless-rendering` runs server-only
(visible in `launch.log`); the smoke scripts pass `headless:=true`, which only
suppresses the operator view; rendering is on the GPU through Mesa d3d12
(`scripts/lib/render.sh`). `gz sim --help` (Gazebo 8.15.0, run locally
2026-12-13) lists `-r`, `-s`, `--headless-rendering`, `--iterations`,
`--initial-sim-time` and `-z` (update rate) but no option that makes the world
run faster than its real-time factor target without raising that factor. `camera:=false` and `lidar:=false` exist as launch
arguments, but the run is paced at real time, so dropping them would not
shorten it; whether the Intermediate task runs without a camera is
unverified. The start-up, teardown and scoring (26 s, 10%) are the only
overhead, and each case launches its own Gazebo with its own world, so there
is nothing to share between cases.

**What cannot change.**
- *A faster car:* ruled out by the standing rule.
- *A faster-than-real-time sim:* `motion_authority` measures its command,
  state and clock timeouts on the wall clock (`SteadyClock` in
  `motion_authority_checks.cpp` lines 73, 192 and 332; a 20 ms wall timer at
  `motion_authority.cpp:213`; `command_timeout_s` 0.2 in the session limits).
  Raising the world's factor would make those fire against sim time that has
  moved on. Also ruled out by the standing rule.
- *Several Gazebos at once:* ruled out by the standing rule.

**What exists for shorter cases.** `--cases` selects among fixed names per mode
(`nominal`, `crosswalk`, `red_green` for `intermediate`; `test-sim.sh` lines
227 and 447 at `8e184ed`). There is no per-feature Intermediate
case. Other modes show that short cases are possible: from earlier
`test-sim.sh` logs in the evidence directory, `parking free` took 51 to 54 s,
`roundabout empty` 30 to 38 s, `signal green` 38 to 43 s, and `parking
occupied` 17 s. That last number is close to the fixed overhead of one Gazebo
case.

**How a mid-route case would work, from the code.**
- A case manifest may replace the scene's `start` and `route`:
  `parking_scenarios.manifest_for_case` sets `start`, `route.via` and
  `route.to`; `course_world.load_course_scene` applies per-task and per-case
  manifests; the launch passes the manifest's start to the matcher as an
  explicit `start_id` (`practice.launch.py` line 609;
  `course_matcher_node.cpp` lines 64 to 66 say an explicit `start_id`
  overrides the task's), so the task's own `start_id` does not block it.
- The handler sequence on a route task is built from the landmarks on the
  route (`route_sequence`, `route_steps.hpp`), so a shorter route gives a
  shorter handler list. Not run to confirm for the Intermediate task.
- The overlay already has `start_bottom` (node 224, past the bays) and
  `start_bays` (s 27.45). A start before `sl_bottom_road` (s 23.13) would be
  one new line in `practice_intermediate_section_overlay.yaml`. It changes the
  overlay's hash, which the recorded sessions carry; no frozen S6/S7 baseline
  uses this overlay (unverified for every consumer).
- `score_intermediate` builds its signal and ring events
  unconditionally from `signal_events.route_binding` and
  `roundabout_events.route_entry`, which fail on a route with no signal or
  ring, so it needs those events made conditional on the landmarks on the
  route (about 40 lines).
- The smoke's `CASES`, `intermediate_scenarios.CASES` (the launch argument's
  choices follow it) and `test-sim.sh`'s two lists (names it accepts, and the
  case array) each name the cases, so a new case is three small edits plus the
  manifest.

**Time estimates, from run 4's timeline (estimates, not measured).**

| Case | Sim s | Wall s with 26 s overhead |
| --- | --- | --- |
| Full nominal (measured) | 221 | 251 |
| Start at s 19.5, before `cw_east_road`: east crosswalk, bottom-road stop line, obstruction, bay | about 100 | about 125 |
| Start at s 22.4, 0.7 m before `sl_bottom_road`: stop line, obstruction, bay | about 81 | about 105 |
| Same start, finishing at the end of the bypass (needs a `RouteFinish` task; `signal_junction` and `roundabout` use that pattern in `task_definition.cpp`; composition with `Bypass` unverified) | about 45 | about 70 |

The bypass (26 s), the bay approach (19 s) and the reverse (18 s) are 63 s of
every tail case whatever the start, and they run at reduced speed.

## 4. Gate hole

At `8e184ed`, `ros2_ws/src/uamc_bringup/test/test_route_events.py` is not in
`ros2_ws/src/uamc_bringup/CMakeLists.txt` (`grep route_events` finds nothing at
`HEAD`; `git log -S route_events_test` finds nothing). A scan of
`test/test_*.py` against the CMake file shows it is the only unregistered
bringup test; `uamc_sim` has one more, `test_dataset_extras.py`. The incremental
gate log of the same day has the `pytest` lines for `scorer_core_test` and
`crosswalk_events_test` and none for route events. The file came with the stop
line work in `e2c6871`. The scorer tests that would have caught the bus-lane and
standstill bugs (`test_only_the_painted_polygon_of_a_bus_lane_counts_not_the_zones_edges`,
`test_standstill_runs_measure_a_half_second_stop_in_full`) therefore run only if
someone runs them by hand. Registering it is one line next to
`crosswalk_events_test`. Whether the WIP worker ran them by hand is unverified.

## 5. Ladder: cheapest first

Each rung is a reason not to start the next. Times for builds come from the
2026-12-12 and 2026-12-13 development logs and the
[testing guide](../guides/testing.md#fast-development-loop-opt-in).

**Change to the scorer** (`uamc_bringup` scorers and `*_events.py`)
1. Rescore the last recording offline (7 s, no build). Do this before any
   edit to see the failure reproduce, and after the edit to see it clear.
2. Run the scorer's pytest files by hand from source (see the command below;
   register `test_route_events.py` first). Seconds. Add a case at the real
   truth rate (50 Hz) for any timing change.
3. `./scripts/test-ros.sh --incremental --packages-above uamc_bringup` once,
   when happy.
4. `test-scorer-compat.sh` only if `score_basic`, `score_practice` or an
   archived `.msg` changed. `score_intermediate` is not covered by it.
5. One full Intermediate nominal.

**Change to the bypass or route handlers** (`uamc_mission`)
1. `test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 4`:
   0:35 recorded in the guide; the dev logs show the build at 7 to 45 s and
   the mission tests at about 17 s.
2. Rescore the last bag to check that the scorer's view of the change is what
   you expect (the bag is the old behaviour, so only the scorer's windows and
   tolerances can be judged, as in section 2).
3. A kinematic closed loop with the handlers (to build, 250 to 400 lines).
4. A tail case, when built (about 105 s).
5. One full nominal.

**Change to the overlay, zones or the scene** (`uamc_course`, `uamc_sim`)
1. `uamc_course` tests and `uamc_sim` pytest (`test_track_paint.py`,
   `test_intermediate_scenarios.py`, `test_course_world.py`). They read the
   installed overlay, so an incremental build of `uamc_course` comes first.
2. Route geometry and zone-coverage checks at each hold pose (to build).
3. `./scripts/test-sim.sh course` (the teleport smoke, no driving; not timed
   here).
4. A tail case, then one full nominal.

**Change to the planner** (`uamc_course` routing)
1. `uamc_course` ctest (route, reference and keep-out cases).
2. `test_course_route.py` and `test_route_bypass.cpp` keep-out cases.
3. `./scripts/test-sim.sh localize --incremental` (the T5 route drive; sim,
   not timed here).
4. One full nominal.

Command for rung 2 of the scorer ladder. The shape is the gate's own, taken
from the incremental log (`python3 -u -m pytest <file>`, log line 7787). I did
not run it, as the brief excluded test runs:

```bash
(unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
 source /opt/ros/jazzy/setup.bash; source ~/.cache/uamc-ros-ws/<hash>/install/local_setup.bash
 export PYTHONPATH=$PWD/ros2_ws/src/uamc_bringup:$PYTHONPATH
 python3 -m pytest ros2_ws/src/uamc_bringup/test/test_route_events.py \
   ros2_ws/src/uamc_bringup/test/test_scorer_core.py \
   ros2_ws/src/uamc_bringup/test/test_crosswalk_events.py -q)
```

Facts for `ros2 bag convert` (Context7, `ros2/rosbag2` README, 2026-12-13): an
output YAML with `topics: [...]` or `exclude_topics` writes a smaller bag, and
an input YAML may set `start_time_ns` and `end_time_ns` to cut a time window. A
trimmed recording (truth, status, zones, result, plus `course_view.json` and
`session.json`) would make a small committed fixture from a real run. The
scorer's checks depend on the probe's `start_s` and `result_s` window, so a
trimmed bag needs a matching hand-made `check.json`. Not tried.

## What is unverified

- The pytest command above (not run).
- Whether `camera:=false` works for the Intermediate task, and whether it
  changes anything (the run is paced at real time).
- That a tail case composes with the existing handlers and task registry; the
  wall-time estimates for tail cases.
- Why the sim clock advanced only 0.17 s in the 4.3 s between `/clock`
  appearing and Start (a start-up slowdown is the likely reading).
- Whether the drift to the left in `approach_bay` is deliberate parking
  pre-positioning.
- The overlay-hash consumers a new overlay start would touch.
- Whether a bicycle-model loop reproduces Gazebo's return behaviour to the
  centimetre.
- That a half-written bag from a still-running recording can be read; no
  live-scoring design is proposed for that reason.
- Times of `test-sim.sh course` and `localize`.

## Earlier related record

[Faster test-gate development loop on 2026-12-09](2026-12-09-test-gate-speed.md)
measured the build and unit-test side (`--incremental`, `--ctest-jobs`) and
found the sim smoke cases to be waits on simulated driving with nothing safe to
trim. That finding holds for the Intermediate run in the same way: its time is
the route length over the cruise speed.
