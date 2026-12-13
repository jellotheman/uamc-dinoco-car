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

## 7. Reconciliation at `021837d` (added 2026-12-13)

Added after sections 1 to 6, which stay as written. Inputs: the
[architecture analysis](2026-12-13-architecture-review-analysis.md) and the
[competition run walkthrough](2026-12-13-competition-run-walkthrough.md), both
written at `b007b1f`. Every claim below was re-checked against the source at
`021837d` on `inc3-stage-c`. `git diff b007b1f 021837d -- ros2_ws scripts` is
empty, so the analysis's line numbers still hold. Source and simulation
evidence only; nothing here is physical evidence.

### 7.1 Section 4 superseded

Section 4 described T12 before it closed. Its three items now read:

| Section 4 item | Status at `021837d` | Evidence |
| --- | --- | --- |
| Stop sign | **Superseded: done in sim.** Route `kind: stop` lines with a conflict zone and a full stop (`6604499`), mirrored for keep-left (`e2c6871`), scored as `route_stop_line`. | `practice_mission.cpp:140-141, 396-399, 423`; `yield_handler.cpp:40-50`; [stage C close](../handoffs/2026-12-13-increment-03-stage-c-close.md) §1 |
| Static obstruction | **Superseded: done in sim.** `RouteBypassHandler` and `RouteObstruction` (`6ae8d78`, `b6843de`, `54bf2dc`); Intermediate lists `bypass` (`task_definition.cpp:124-126`). One `intermediate --cases nominal` passed at `54bf2dc`. | Stage C close §1 |
| Red-light hold before the crosswalk | **Partly superseded.** The upstream hold works in the nominal run. The permission-loss transition in the last paragraph of section 4 is **still present** (7.2). | `signal_handler.cpp:61-79` |

The "Open" labels and the uncommitted-code notes in section 4 are therefore
superseded. The stage C close note lists the checks the user skipped at
close (code review, clean rebuild, per-mode sims after `2e775f0`, replay,
real-detector run). They are still not run.

### 7.2 Signal permission-loss: confirmed

`SignalHandler` sets `entered_` only when the front reaches the signal line
itself: `input.along_track_m + footprint_front_m_ >= line_.route_s_m`
(`signal_handler.cpp:61-65`). Mission moves the stop point short of the
crosswalk with `hold_short_m`, but keeps `route_s_m` at the line
(`stop_target.cpp:56-72`, `practice_mission.cpp:377-384`). The handler holds
whenever `!entered_ && !permitted && distance <= stop_distance`
(`signal_handler.cpp:73-79`), and the distance is clamped at zero past the
stop point (`stop_target.cpp:87`). So if green or the clear exit is lost after
the car passes the crosswalk's near edge and before its front reaches the
line, the car holds on the crosswalk. `YieldHandler` has the same shape for a
stop line held short of a crosswalk (`yield_handler.cpp:11-13, 55`): an
`Occupied` zone clears `released_` (`:36-37`) while `entered_` is still false.
No unit test or sim case covers this transition.

### 7.3 Corrections to the analysis

1. **D-2: the scorers do not refuse a repeat visit.** The analysis says the
   scorers "refuse anything other than exactly one". That holds for two
   *different* matching features. For two passes over the *same* feature
   the scorers count one: `signal_events.route_binding` tests membership in
   `set(pairwise(edges))` (`signal_events.py:65-77`), and
   `roundabout_events.route_entry` tests `entry['edge'] in route`
   (`roundabout_events.py:56-69`). Mission also binds only the earliest pass
   (`expected_stop_ahead` keeps the smallest `s`, `stop_target.cpp:31-35`;
   `signal_handler.cpp:41`, `roundabout_handler.cpp:20`). Both sides silently
   drop a second pass. A guard must be added to **both** mission and scorer.
2. **D-6: the steering change has two conditions the analysis does not
   state.** (a) `drive_route` turns a missing steering into a hold
   (`practice_mission.cpp:1014-1017`) using the route tracker's
   `std::optional`. If the published steering becomes the arbiter's, this
   check must test the steering actually used, or a failed route tracker
   would drive on the fallback `0.0` passed at `:1008`. (b) Freezing steering
   during a hold changes every route task's hold, not only Intermediate and
   parking. Its check must include `signal` and `roundabout`.
3. **D-6: `live()` is only the first live handler** (`task_runner.hpp:96-97`).
   Joined steps (`route_steps.cpp:19-20`) put more than one handler in the
   stack, and the two `dynamic_cast`s (`practice_mission.cpp:959-960,
   1002-1003`) see only the first. Today the bypass and parking steps carry no
   `hold_s_m`, so they are never joined to an earlier step. A later step
   could still be joined to them. A `live_as<T>()` helper must search every
   live handler, not only the first.
4. **"The car has no reverse" is a software statement.** The ESP32 firmware
   accepts a throttle in [-1, 1] and writes `1500 + 300 × throttle` µs
   (`uamc_firmware/dinoco_esp32/drive_pwm.h:77, 95-107`). The Pi refuses
   negative speed: `actuator_calibration.cpp:505-506` throws "reverse
   unsupported". The actuator sweep caps throttle to [0, 0.45]
   (`uamc_bringup/README.md:454`). The physical launch accepts only tasks
   whose registry `physical` flag is set, which today is Qualification only
   (`physical_practice.py:43, 108-116`; `task_definition.cpp:58`). Whether the
   car's ESC reverses, and how (some hobby ESCs brake before reversing), is
   unmeasured: car check C1.
5. **D-5 reader equivalence holds, with one stamp difference.** For Basic's
   only producer, the LiDAR check sets `meta.valid`, `confidence = 1` and
   `coverage` 0 or 1 (`stopping_assessment.cpp:200-211`), so
   `zone_observation` (`signal_observations.hpp:20-49`) and Basic's cast
   (`basic_course.cpp:315-324`) give the same coverage. They differ in the
   stamp: Basic stamps an `Unknown` zone, `zone_observation` leaves it at 0.
   Basic's `clear_after_hold` reads the stamp only for `Clear`
   (`basic_handlers.cpp:23-27`). A unit case must pin that.
6. **D-7 confirmed, with the manifest values.** The launch always passes the
   manifest's start (`practice.launch.py:609`; `localize_sim.launch.py:61`),
   so the registry `start_id` fallback (`course_matcher_node.cpp:64-73`) never
   runs. The manifest starts are `start_route`, `start_ring_318` and
   `start_bays` (`course_intermediate.json:22, 31, 38`), the same names as
   the registry's (`task_definition.cpp:86, 98, 111, 129`).
7. **D-8: no new package dependency is needed.** Authority already depends
   on `uamc_course` (`uamc_authority/package.xml:12`). IF-RUN gives the parking
   finish criteria to mission (`interface-control.md:288-292`), and
   `/authority/complete_run` asks authority for "current continuous finish
   proof" (`:476`). Section 3's D-8 still stands.

### 7.4 Section 3 at `021837d`

| Finding | Still true? | Change since section 3 |
| --- | --- | --- |
| D-1 | Partly | Joined route groups exist (`9aa8a01`). No standing constraint. |
| D-2 | Yes | Both sides drop a repeat pass (7.3 item 1). |
| D-3 | Requirement part closed for REQ-ROUTE-05 in sim | T12 added a duplicate: `RouteBypassHandler` repeats `BypassHandler`'s departure test, 3.0 m cap and 0.10 m margin (`route_bypass.cpp:192-202`, `basic_handlers.cpp:13-16, 256-258`). |
| D-4 | Yes | Restated in section 6. |
| D-5 | Yes | A third rule exists: the route stop line's full stop (`yield_handler.cpp:40-50`), which matches Basic's crosswalk semantics. |
| D-6 | Yes, now three paths | Route bypass steering via `RouteObstruction` and a manual override (`practice_mission.cpp:1002-1012`). Route holds do not freeze steering (`:1024` against `:882`). |
| D-7 | Yes | Registry `start_id` unused at runtime (7.3 item 6). |
| D-8 | Yes | — |
| D-9 | Yes | Route `:1025-1048`, Qualification `:1073-1089`, Basic `basic_course.cpp:573-633`. |
| D-10 | Yes, grown | `truth_samples` and `car_corners` in `route_events.py:20-29`; `rectangle` and `overlap` in `parking_events.py:22-54`; return tolerance 0.08 m in `score_intermediate:30` against the mission's 0.06 m. |
| D-11 | Yes | — |

The post-T12 plan carries the dispositions and the refined groups.

## 8. Corrections at `42aead1` (added 2026-12-13)

Added after section 7, which stays as written. No driving code changed between
`021837d` and `42aead1` (only the actuator sweep, the Pi scripts and the
`uamc_course` rosdep key), so section 7's line numbers still hold.

- **Section 6, "the recorder keeps it", is true on the car only.** In
  simulation `/local_costmap` is in neither `RECORD_TOPICS` nor
  `OPTIONAL_RECORD_TOPICS` (`practice.launch.py:44-67`), and the launch comment
  says so (`:586-587`). The physical launch records it as optional
  (`physical_practice.py:69`).
- **D-4: the lane camera already runs on route tasks.** `lane_perception` starts
  in every sim session (`practice.launch.py:580`). Route tasks do not read it
  because they declare only `CourseReference`.
- **Section 7.3 item 4 has moved on.** Car check C1 passed on 2026-12-13: the
  ESC reverses with no brake-first step and the wheel speed is negative in
  reverse ([car commissioning](../../guides/car-commissioning.md) T8). The
  Pi adapter still refuses negative speed (`actuator_calibration.cpp:505-506`)
  and the physical launch still accepts only Qualification, so physical
  parking is now blocked by software, not by the ESC.
- **Pedestrians and crosswalk occupancy on the car.** On route tasks the
  crosswalk zone state comes only from the sim truth observer. The detector's
  observation node publishes pedestrians on `/perception/objects`
  (`observation_node.cpp:86, 281`), and no mission or authority code reads
  that topic. The LiDAR zone check serves Basic's one crosswalk and one
  intersection only (`stopping_assessment.cpp:91-103`). On the car, nothing
  yet produces a route crosswalk's occupancy.
