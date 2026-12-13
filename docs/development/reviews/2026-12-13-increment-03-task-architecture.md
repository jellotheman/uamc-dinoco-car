# Increment 3 task architecture and consistency review

Read-only review of how the six tasks (Qualification, Basic, `signal_junction`,
`roundabout`, `parking`, `intermediate`) sit on the Increment 3 architecture.
The original review examined `ce33c21` on `inc3-stage-c`. The 2026-12-13
corroboration checked that baseline, HEAD `9aa8a01` and the uncommitted T12
changes in the Stage C worktree. Sections 1 and 2 describe the baseline.
Findings that changed identify their checkpoint. Bare source references are
relative to `ros2_ws/src/` unless they start with `docs/` or `scripts/`.
The review used source inspection and existing test logs. The four route
tasks are simulation-only.

**Words used.** A *module* is anything with an interface (what a caller must
know) and an implementation (the code behind it). A module is *deep* when a
small interface hides a lot of behaviour. A *seam* is the place where
behaviour can be swapped without editing the caller. An *adapter* is the
concrete thing plugged into a seam. *Locality* means that a change or a bug
stays in one place. An *evidence type* is the struct of observations that a
task's rule handlers read each tick.

## 1. Layers and their owners

```mermaid
flowchart TB
  course["uamc_course<br/>snapshot, overlay, route, ArcLengthPath"]
  task["uamc_task<br/>TaskDefinition registry (+ tasks.json)"]
  sim["uamc_sim<br/>course_world.py, *_scenarios.py, truth_observer"]
  perc["uamc_perception<br/>lane, course marks, stopping assessment, detectors"]
  loc["uamc_localization<br/>course matcher: route_progress, map->odom"]
  mission["uamc_mission practice_mission<br/>three task adapters -> TaskRunner<Evidence> -> arbiter -> TaskPolicy"]
  auth["uamc_authority<br/>required inputs, reverse gate, finish rules"]
  score["uamc_bringup<br/>scorer_core + *_events.py evaluators"]
  course --> sim & loc & mission & auth & perc
  task --> mission & auth & loc & perc & score
  sim -->|"/perception/* (source=truth)"| mission
  perc -->|"/perception/* (camera, scan)"| mission
  sim -->|"/perception/landmarks"| loc
  perc -->|"camera landmarks when enabled"| loc
  loc -->|"/localization/route_progress"| mission & auth
  mission -->|"intent, request, TaskState"| auth
  sim -->|"/sim/truth"| score
```

| Layer | Owner (files) | Role |
| --- | --- | --- |
| Course snapshot and overlay | `uamc_course/include/uamc_course/snapshot.hpp`, `overlay.hpp`, `reference.hpp`; one route builder `course_route.hpp:45-54` | The only reader of the GraphML and overlay files. Every node that needs a route (mission, authority, matcher, perception route binding, truth observer) calls `declare_route_setup` and `build_course_route`, so they all share one arc-length `s`. |
| Task definition and registry | `uamc_task/include/uamc_task/task_definition.hpp:70-110`, `src/task_definition.cpp:45-134`; launch mirror `uamc_task/uamc_task/tasks.py` | One `TaskDefinition` per task: reference sources, state sources, `FinishRule`, handler kind list, `reverse_allowed`, `start_id`. |
| Mission tick loop | `uamc_mission/include/uamc_mission/task_runner.hpp:38-166`, `rule_handler.hpp:110-183`, `arbiter.hpp`, `task_policy.hpp` | One `TaskRunner<Evidence>` template does the propose, arbitrate, hold, settle and sequence steps for every task. |
| Stop target | `uamc_mission/include/uamc_mission/stop_target.hpp`, `src/stop_target.cpp` | `decide_stop_target` decides where a line is: from the camera, or from the route minus a margin. |
| Route-task path | `practice_mission.cpp:827-939` (`drive_route`); `signal_handler.hpp:42-67` (`RouteEvidence`), `:69` `SignalHandler`, `:95` `RouteFinishHandler`; `yield_handler.hpp:43`; `parking_handler.hpp`; `route_steps.cpp`; `crosswalk_route.cpp`; `roundabout_handler.cpp` (binding only) | Binds each listed kind to its features on the route, then runs them in route order. |
| Basic path | `src/basic_course.hpp/.cpp` (ROS adapter), `basic_policy.hpp:64-93` (`BasicEvidence`), `:144` `BasicPolicy`; `basic_handlers.hpp:68-132` (`StopLineHandler`, `CrosswalkHandler`, `BypassHandler`, `FinishMarkerHandler`); `bypass.hpp` | Drives on the lane camera with odometry progress. |
| Qualification path | `qualification_policy.hpp:33-75` (`ObstacleStopHandler`, `QualificationEvidence`); inline in `practice_mission.cpp:744-776, 955-971` | Lane steering plus the stopping assessment. |
| Motion authority | `uamc_authority/src/motion_authority.cpp:44-52, 97-99`; finish rules `motion_authority_finish.cpp:94-184`; reverse gate `authority_rules.hpp:103-105` | Gates every task from the same registry. |
| Localization | `uamc_localization/include/uamc_localization/route_localizer.hpp:168`, `src/course_matcher_node.cpp:38-121` | Runs only in course sessions (`practice.launch.py:599-611`). |
| Observations | Truth observer `uamc_sim/src/truth_observer*.cpp` (publishes `/perception/{signs,signals,bays,zones,landmarks}`); detectors in `uamc_perception`; Basic zones from the LiDAR region check `uamc_perception/src/stopping_assessment.cpp:103` | The same message types come from different producers. |
| Sim world and scenarios | `uamc_sim/uamc_sim/course_world.py` (all three courses), `practice_scene.py:44` (`derive_scene` for Qualification and Basic), `signal_/roundabout_/parking_/intermediate_scenarios.py`; manifests `uamc_sim/config/course_*.json` | Builds the world and each test case from the course snapshot. |
| Scorers | `uamc_bringup/uamc_bringup/scorer_core.py:357-383` (dispatch by event kind, ledger by event ID); `practice_events.py`, `basic_events.py`, `signal_events.py`, `roundabout_events.py`, `parking_events.py`, `crosswalk_events.py`; scripts `uamc_bringup/scripts/score_*` | Judge each run from sim truth. |

## 2. Per-task setup

| | Qualification (`obstacle_stop`) | Basic (`basic_heat`) | `signal_junction` | `roundabout` | `parking` | `intermediate` |
| --- | --- | --- | --- | --- | --- | --- |
| Definition | `task_definition.cpp:50-61` | `:63-76` | `:78-88` | `:90-100` | `:103-114` | `:119-131` |
| Handlers | `obstacle_stop` | `stop_line, crosswalk, bypass, finish_marker` | `signal, route_finish` | `roundabout, route_finish` | `parking` | `crosswalk, signal, roundabout, parking`, sorted by route position |
| Handler classes | `ObstacleStopHandler` | the four `BasicHandler`s (`basic_handlers.cpp:385-394`) | `SignalHandler`, `RouteFinishHandler` | `YieldHandler` (`kRoundaboutYield`), `RouteFinishHandler` | `ParkingHandler` | `YieldHandler` (×n crosswalks), `SignalHandler`, `YieldHandler`, `ParkingHandler` (`practice_mission.cpp:571-604`) |
| Evidence type | `QualificationEvidence` | `BasicEvidence` | `RouteEvidence` | `RouteEvidence` | `RouteEvidence` | `RouteEvidence` |
| Reference | lane tracker | lane tracker (bypass: its own tracker) | course reference | course reference | course reference; reverse plan in the bay frame | course reference plus the bay plan |
| Position read by handlers | none | odometry progress | route `s` | route `s` | route `s`, then odom pose | route `s`, then odom pose for parking |
| Finish rule | `ObstacleBand` 0.12–0.32 m | `MarkerBand` 0.44–0.62 m | `RouteEnd` | `RouteEnd` | `BayPose` (1 cm, 8°) | `BayPose` |
| Observations | `/assessment` (scan), lane | `/perception/course_features`, `/perception/zones` (LiDAR), `/scan`, lane | `/perception/signals`, `/perception/zones` (exit), route progress | `/perception/zones` (ring) | `/perception/bays`, TF `odom`/`map` | signals, zones, bays |
| Sim cases | `qual`: nominal, operator_stop, adjacent, input_loss (`bringup/test/practice_smoke.py`) | `basic`: 6 cases (`test/basic_smoke.py`) | 7 in the gate, 8 accepted by `signal_scenarios.py` including `normal` | 5 (`roundabout_scenarios.py:9`) | 3 (`parking_scenarios.py:10`) | 3 (`intermediate_scenarios.py:17`) |
| Scorer | `score_practice` + `practice_events.py` | `score_basic` (881 lines) + `basic_events.py` | `score_signal` + `signal_events.py` | `score_roundabout` + `roundabout_events.py` | `score_parking` + `parking_events.py` | `score_intermediate`, which reuses signal, roundabout and parking and adds `crosswalk_events.py` |
| Course scene | practice straight (`course_qualification.json`) | practice straight (`course_basic.json`) | Intermediate, route `task_routes` | Intermediate, case-built route | Intermediate, `parking` block | Intermediate, default route |

## 3. Consistency findings

### What the tasks already share

These mechanisms are each owned in one place:

- **One registry.** Mission, authority, the matcher, perception, the operator
  view and the launch all read `TaskDefinition`. The launch reads it through
  `tasks.json` (`task_definition.cpp:163-189`, `tasks.py`).
- **One tick loop.** All three paths instantiate `TaskRunner<Evidence>`
  (`basic_policy.hpp:159`, `qualification_policy.hpp:73`,
  `practice_mission.cpp:602`). The shared runner has three evidence types
  and three adapters.
- **One route parameterisation.** `build_course_route` (`course_route.hpp:45`)
  serves every node, and `along_track()` (`rule_handler.hpp:55-58`) is the
  one place that chooses between route `s` and odometry.
- **One owner for the bay finish criteria.** `FinishRule`
  (`task_definition.hpp:45-51`) holds them, and the scorer reads the same
  numbers through `registry_json` (`parking_events.py:14-15`).
- **Reverse is gated twice from one flag.** The task's `reverse_allowed` and
  the live `TaskState.reverse_allowed` must both be set
  (`authority_rules.hpp:103-105`).
- **One world writer and one scorer core.** `course_world.py` draws all three
  courses. Evaluators are registered by kind in `scorer_core.py:357-383`.

### Divergences, ranked by cost in Increments 4 and 5

**D-1. Route steps can overlap within a sequenced group (cost: high,
Increment 4).** At `ce33c21`, tasks activated one handler at a time even
though the arbiter could combine several proposals. At `9aa8a01`, a route
step joins the preceding step's group when its hold point is at or before
that step's feature position. This makes the Intermediate junction's
crosswalk and signal handlers live together. The runner waits for the
group to finish before activating the next group. Standing or
range-activated constraints for speed zones and following remain open.
`TaskState` identifies the handler that supplies the arbiter's reason, and
the shared publisher advances the epoch when that handler, the phase ID
or the hold state changes.
[Route grouping](../../../ros2_ws/src/uamc_mission/src/route_steps.cpp) ·
[Task runner](../../../ros2_ws/src/uamc_mission/include/uamc_mission/task_runner.hpp) ·
[State publisher](../../../ros2_ws/src/uamc_mission/src/task_state_publisher.cpp)

**D-2. Signal and roundabout bind only one feature (cost: high,
Increment 4).** `signal_route` and `roundabout_route` keep only the earliest
match (`signal_handler.cpp:41`, `roundabout_handler.cpp:20`). Mission builds
one step for each (`practice_mission.cpp:126-139, 359-363`). The scorers
refuse anything but exactly one (`signal_events.py:64-70`,
`roundabout_events.py:56-66`). A later circuit with multiple controls or
repeat passes would need per-pass bindings. Crosswalks already bind one
entry per pass (`crosswalk_route.cpp:13-30`, `RouteStep.binding`), which is
the pattern to copy.

**D-3. Basic and Qualification remain lane-based, and route bypass is open
(cost: high, T12 and Increment 4).** Intermediate and later combined tasks
need the Basic events on the same route.

- Mission picks one of three policies from the handler set. If more than one
  matches, it refuses (`practice_mission.cpp:108-118`). So a route task that
  lists `stop_line` or `bypass` throws at start.
- Basic handlers are `RuleHandler<BasicEvidence>`. They read camera
  distances and odometry, and they share `BasicRunState`
  (`basic_policy.hpp:119-132`). They cannot be placed in a
  `TaskRunner<RouteEvidence>`.
- Basic's `StopLineHandler` accepts a route expectation and its factory
  supplies none. Uncommitted T12 code adds a separate route binding that
  creates a full-stop `YieldHandler` per pass over a `kind: stop` line and
  requires a named conflict-zone polygon. Mission inserts these steps from
  the overlay for route tasks. The registry policy conflict still applies
  when the task definition itself lists `stop_line`. The Intermediate
  fixture still lacks a stop-sign event. See [T12 closeout](#4-t12-closeout).
- The bypass is built in the lane frame from `LaneAlignment` on a straight
  lane (`bypass.hpp:43-53`). Only its side comes from the course
  (`course_context.hpp:29-32`).
- Basic is refused on course scenes (`practice.launch.py:345-346`). The
  matcher runs only in course sessions (`:599`).
- The Basic scorer asserts a straight lane along world X
  (`basic_events.py:46-50`). Its docstring already names the fix: take the
  position from the overlay item's place on the route (`:12-14`).
- Qualification's obstacle stop reads only `QualificationEvidence` and
  `/assessment` (`qualification_policy.hpp:25-29`). No route task has an
  in-path obstacle rule beyond authority's stopping veto.

**D-4. The route tasks never use the lane tracker (cost: high on the car,
Increment 4).** Each task has a single fixed reference source: lane for
Qualification and Basic, course for the rest (`task_definition.cpp:53, 66,
81, 93, 106, 122`). D4 envisaged "the lane where there is paint, the course
reference inside a junction, roundabout or bay". Route tasks steer only from
`map` and odometry through the matcher. The plan already notes that the car
needs a lateral measurement. Stage A measured route-tracking and
localization errors in simulation. The C4 vehicle check still needs to
qualify lateral measurements and correction rates over a drive.
[Stage A results](../plans/2026-12-10-increment-03-intermediate-heat.md#what-stage-a-taught-for-the-stages-that-follow)

**D-5. Two crosswalk rules, two zone readers, two crosswalk scorers (cost:
medium-high; needs a rules decision).**

- *Behaviour.* Basic `CrosswalkHandler` always stops. It goes only on a clear
  view stamped after the hold began (`basic_handlers.cpp:23-27, 172-191`).
  The route `YieldHandler` goes without stopping on a fresh clear view,
  including one taken up to 1.5 m before the hold point
  (`yield_handler.cpp:20-51`, `crosswalk_route.hpp:34`). REQ-BASIC-02
  requires stopping for occupied or uncertain clearance and allows
  continuation when fresh evidence establishes clearance. Basic’s
  unconditional stop is stricter than that requirement. The
  handler kind ID `crosswalk` maps to different classes in each path
  (`task_definition.hpp:61`).
  [REQ-BASIC-02](../../design/system-requirements.md#basic-heat)
- *Zone semantics.* Basic's `find_zone` casts `occupancy` straight to
  `Coverage`, with no coverage, confidence or duplicate check
  (`basic_course.cpp:111-118, 315-323`). The route `zone_observation`
  requires full coverage for Clear and treats any coverage above 0 as
  Occupied (`signal_observations.hpp:20-49`).
- *Producers.* Basic zones come from the LiDAR region check
  (`stopping_assessment.cpp:103`). Route zones come from the truth observer
  in the sim, which is a stand-in for a detector that does not exist yet.
- *Scorers.* `basic_events.py:210` and `crosswalk_events.py:46` hold separate
  crosswalk verdicts.

**D-6. Maneuver paths reach the tracker by two different routes (cost:
medium, Increment 5 overtake).** The Basic bypass gets its steering already
tracked inside `BasicEvidence.bypass_steering_rad`, and the handler copies it
(`basic_handlers.cpp:258-280`). Parking does not supply steering at all.
Instead, the node `dynamic_cast`s the runner's live handler, asks it for
`reverse_reference`, and tracks that (`practice_mission.cpp:851-861,
812-825`). The node passes the result through the runner’s fallback steering argument.
`Proposal` carries a steering value but has no path reference
(`rule_handler.hpp:60-98`). Overtaking would need one of these steering
paths extended or an interface that accepts the maneuver’s reference.

**D-7. Task setup is split between the registry and launch or manifest code
(cost: medium; it grows with every task).** T4 aimed to replace task-name
checks with the registry. The launch still keeps `ROUTE_TASKS` and branches
on task names (`practice.launch.py:237, 306-324, 438-455, 576-577, 610`).
Start ID selection is split between `TaskDefinition.start_id` and the
manifest `start`. The overlay supplies the pose geometry. Launch passes
the manifest’s selected ID to the matcher explicitly
(`:609`), so D12's "declared by the task" only applies when no parameter is
given (`course_matcher_node.cpp:64-70`). Each task's route comes from a
different mechanism: `task_routes` for signal, a case-built route for
roundabout, the `parking` block for parking, and the default route for
intermediate (`uamc_sim/uamc_sim/course_world.py:154-174`). The parking bay
is a manifest value (`practice.launch.py:576`). The matcher's
dead-reckoning gap is a launch special case for `intermediate` (`:610`).
The comment at `:600-602` still says course sessions run Qualification.

**D-8. Authority does not check the bay-pose finish itself (cost: medium,
independent completion verification).** `RouteEnd` and `MarkerBand` are checked
independently (`motion_authority_finish.cpp:162-163`). `BayPose` falls
through to "the scan must leave room to stop" and trusts the mission's own
check (`:111-118`, the comment at `:114-115`). Both parking and
intermediate finish on `BayPose`. Authority independently qualifies joined
stopping evidence, a zero command and continuous measured standstill.

**D-9. `TaskState` is built three ways (cost: low-medium).** The route path
(`practice_mission.cpp:907-930`), the Qualification path (`:955-971`) and
Basic (`basic_course.cpp:573-633`) each build the message by hand.
`phase_id` means three different things: an archived Basic phase number
(`basic_course.cpp:32, 584`), a parking phase or `route_finish ? 1 : 0`
(`practice_mission.cpp:914-915`), or 0 for Qualification. The operator view
uses the handler and phase strings. The shared `TaskStatePublisher` owns
metadata, epochs and decision records. REQ-COMB-03 requires a per-event
trace and leaves phase encoding to the implementation.

**D-10. Duplicated scorer geometry and mission rules (cost: low-medium).**

- `parking_events.py` has centered rectangle geometry and a separating-axis
  overlap check. `scorer_core.py` builds a rear-axle-relative footprint and
  computes minimum separation. The geometry overlaps in purpose, with
  different semantics for touching edges. `crosswalk_events.py` uses
  parking’s overlap check.
- The scorers re-derive mission's bindings in Python:
  `signal_events.route_binding` (`:60-72`), `roundabout_events.route_entry`
  (`:56-68`), and `score_intermediate.crosswalks_before`. The scorer uses
  the earliest bay landmark as its cutoff. Mission ends the sequence at the parking
  inspection step and separately checks the parking approach. These cutoffs
  can drift as routes change. `9aa8a01` also adds scorer-side reconstruction
  of the upstream hold point for the signal verdict.
- `CROSSWALK_RELEASE_WINDOW_M = 1.5` is written in both
  `score_intermediate:18` and `crosswalk_route.hpp:34`.

**D-11. Locality nits (cost: low).**

- `RouteEvidence`, `ZoneEvidence` and `RouteFinishHandler` live in
  `signal_handler.hpp:34-109`.
- `roundabout_handler.hpp` now holds only a binding and some wording.
- The route path only ever takes its stop position from the route: nothing in
  `drive_route` fills `RouteEvidence.stop_line_m`, and `YieldHandler` passes
  `nullopt` (`yield_handler.cpp:15`). So `decide_stop_target` is shared, but
  Basic uses only its camera branch and the route tasks use only its route
  branch.
- The standalone localization launch still uses the sim-only
  `sim_route_driver` (`uamc_mission/src/sim_route_driver.cpp:28-41`,
  `localize_sim.launch.py:64`).

## 4. T12 closeout

The plan checkmark records the earlier truth-observer milestone, when the
three Intermediate cases passed. REQ-ROUTE-05 calls for one recorded run
with the stop-sign, crossing and static-obstruction events and the
assigned signal, roundabout and parking maneuvers. The user chose to address
the three items below before closing T12. The detector-driven run,
full-length replay, crosswalk coverage beyond the car's own lane and a
live parking correction remain separately tracked.
[T12 decisions and prior evidence](../../wiki/2026-12-10-increment-03-decisions.md#implementation-log) ·
[REQ-ROUTE-05](../../design/system-requirements.md#intermediate-heat)

### Stop sign

**Open.** The uncommitted route binding and full-stop handler passed their
unit cases in `test-ros-rule2.log`. The practice overlay still has no
`kind: stop` line. Its comment records the current keep-left interpretation
of the drawing's candidate bars. The placement rule is still open, and
`score_intermediate` has no stop-sign verdict. Revisit this with the chosen
sign, line and conflict-zone placement and a scored Intermediate recording
showing standstill before entry and fresh junction clearance before release.
[Route binding](../../../ros2_ws/src/uamc_mission/src/crosswalk_route.cpp) ·
[Practice overlay](../../../ros2_ws/src/uamc_course/test/data/practice_intermediate_section_overlay.yaml)

### Static obstruction

**Open.** Basic's bypass still depends on the lane-based policy and has no
binding or scorer verdict on the Intermediate route. Revisit this with a
permitted obstruction placement, route-compatible bypass and scored
evidence of clearance and return to the lawful lane in the combined run.
[Mission policy selection](../../../ros2_ws/src/uamc_mission/src/practice_mission.cpp) ·
[Intermediate scorer](../../../ros2_ws/src/uamc_bringup/scripts/score_intermediate)

### Red-light hold before the crosswalk

**Code committed, runtime confirmation open.** The prior run stopped 4 to
7 cm onto `cw_junction_south` at red. It was recorded as an open item under
the then-current practice rules. Commit `9aa8a01` moves the planned hold
point upstream, groups the crosswalk and signal handlers, and adds the
`no_hold_on_crosswalk` footprint check to both scorers.

The saved post-change `signal green` probe timed out while mission waited
for a permitting signal and clear exit. The uncommitted manifest tried
0.90 m forward of the line and then 1.00 m, from 1.27 m at HEAD. The
`test-ros-rule2.log` run found paint under the `tl_junction` head base
and also reported an EKF synthetic standstill covariance failure. The
latest completed run in `test-ros-rule3.log` reported 2,222 tests, 2 failure
entries and 5 skips. Both entries refer to the same signal-head placement
test, which failed on serial retry. The failed assertion checks clearance
from adjacent road paint.

Source inspection also found a transition to check. The signal handler
commits entry at the original signal line while permission is current.
If green or clear-exit evidence is lost after the car enters the earlier
crosswalk and before it reaches that line, the handler can request a hold
on the crossing. The saved green timeout does not reproduce this transition.
Revisit with green, red and red-to-green evidence and a case that exercises
permission loss between the crossing and the line.
[Signal handler](../../../ros2_ws/src/uamc_mission/src/signal_handler.cpp) ·
[Signal scorer](../../../ros2_ws/src/uamc_bringup/scripts/score_signal)

Host-local evidence for this checkpoint is under
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-rules/`.
[Signal green probe log](/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-rules/signal-rule1-r1/signal/green/probe-error.log) ·
[Rule 2 ROS log](/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-rules/test-ros-rule2.log) ·
[Rule 3 ROS log](/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-rules/test-ros-rule3.log)

## 5. Recommendations

Sizes are rough: S is under a day, M is 1–3 days and L is a week or more.
Each item names the divergence it closes.

1. **Make route features first-class handlers (D-2, D-3, D-9; L).** Grow the
   crosswalk pattern into one binder: one `RouteStep` per pass for every
   kind (signal, roundabout, stop line, finish line), and a scorer that reads
   the same per-pass list from the snapshot's `planned_route` instead of
   re-deriving it. Build on the per-pass route stop-line work and make
   route and camera stop distances available where required. Cover Basic
   finish and bypass in the route policy and keep the straight Basic scene
   as a regression case.
2. **Add standing or range-activated constraints (D-1; M).** Build on
   concurrent route groups for constraints that need to outlive a group,
   such as a speed zone or following. Define how the reported handler and
   epoch represent those transitions before Increment 4.
3. **Decide the crosswalk rule once (D-5; S to decide, M to build).** Ask the
   user whether the competition requires a stop at a clear crosswalk. Then
   keep one handler and one zone reader (`zone_observation`), and one
   crosswalk evaluator.
4. **Give maneuvers a path seam (D-6; M).** A maneuver `Proposal` returns a
   reference (a path, its direction and frame), and one mission call tracks
   it. Bypass and parking become two adapters of that seam, and overtake
   becomes the third. Build the bypass reference in the route frame.
5. **Allow a lane source on route tasks (D-4; M in sim, car-gated).** Let the
   task definition allow several reference sources, with the active one per
   segment chosen from overlay data (paint present or not). This is a C4 car
   question first.
6. **Move task setup into the registry (D-7; S to M).** Add `route` (via,
   to), the parking bay and matcher tuning to the task definition or a single
   per-task manifest block. Drop `ROUTE_TASKS`, and make the matcher take
   `start_id` from the task.
7. **Add an authority bay-pose check (D-8; M).** Authority would check the
   bay pose from route progress and the overlay bay, just as it checks
   `RouteEnd`. Needed before parking on the car (after C1).
8. **Tidy-ups (D-9, D-10, D-11; S each).** Add one `TaskState` builder. Move
   the parking geometry into `scorer_core`. Export the release window once.
   Move the route types to `route_evidence.hpp`.

## 6. Map comparison and steering facts (added 2026-12-13)

Added after this review was written, at `933a8d6`. Simulation and source evidence only. Full report and
images: `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-obstruction/map-comparison.md`
(local evidence, not in the repository).

- **One track everywhere.** The operator overhead map, the Gazebo floor and every T9–T12 recording use
  the organiser's track: GraphML `4e946838…` and the drawing `Track.svg` `5ed9ba62…`. The overlay hash
  changed per ticket as edits landed. No stale install or old course was in use.
- **The overhead map is a schematic.** It draws only the section's graph edges as straight bands with
  lane lines at a fixed offset, plus overlay marks (`course_view.cpp:141-166`). It never draws the
  organiser's paint. Turning edges inside the junction and the ring cross each other there. Only 35 %
  (junction) and 59 % (ring) of its lines lie on paint, against 88–100 % elsewhere.
- **New finding for D10 (traffic side).** Four overlay stop lines have no drawn bar within 3 cm:
  `sl_junction_north`, `sl_bottom_road`, `sl_ring_318` and `sl_ring_342`. The drawing's bars are placed
  for keep-right traffic, and the course is read keep-left. In simulation the car stops at the overlay
  line. On the car, a camera stop-line distance (`decide_stop_target`) would see the drawn bar in a
  different place. D10's question to the organiser is still open and now gates camera stop lines on the
  route (D-11, AR4, AR7).
- **D-4, stated precisely.**
  - Route tasks steer along the Dijkstra route (`DijkstraRouteProvider`, `plan_route_reference`). Mission
    passes a window of that route to the selected tracker (`practice_mission.cpp:976`).
  - The default tracker is our own pure pursuit, `lane_steering` (`effective_session.py:49, 52`). The
    T12 nominal run recorded it for both lane and bypass. Nav2 RPP runs only with `tracker:=rpp`.
  - Camera lane detection is not a steering source on route tasks.
- **Local costmap.** `practice.launch.py:593` starts the standalone `/local_costmap` and the recorder
  keeps it. No mission, authority or tracker code subscribes to it. The RPP host builds its own costmap
  with no layers (`nav2_controller_tracker.cpp:113-115`). Obstacle stopping comes from authority's
  stopping assessment on the scan. Whether route tasks should use the costmap has no ticket yet.
