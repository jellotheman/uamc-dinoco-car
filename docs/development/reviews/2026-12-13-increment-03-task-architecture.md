# Increment 3 task architecture and consistency review

Read-only review of how the six tasks (Qualification, Basic, `signal_junction`,
`roundabout`, `parking`, `intermediate`) sit on the Increment 3 architecture.
All claims are dated to commit `ce33c21` on `inc3-stage-c` (2026-12-13). File
references are relative to `ros2_ws/src/` unless they start with `docs/` or
`scripts/`. Nothing here was built or run. This is sim-only code, and none of
it is physical evidence.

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
  loc -->|"/localization/route_progress"| mission & auth
  mission -->|"intent, request, TaskState"| auth
  sim -->|"/sim/truth"| score
```

| Layer | Owner (files) | Role |
| --- | --- | --- |
| Course snapshot and overlay | `uamc_course/include/uamc_course/snapshot.hpp`, `overlay.hpp`, `reference.hpp`; one route builder `course_route.hpp:45-54` | The only reader of the GraphML and overlay files. Every node that needs a route (mission, authority, matcher, perception route binding, truth observer) calls `declare_route_setup` and `build_course_route`, so they all share one arc-length `s`. |
| Task definition and registry | `uamc_task/include/uamc_task/task_definition.hpp:70-110`, `src/task_definition.cpp:168-258`; launch mirror `uamc_task/uamc_task/tasks.py` | One `TaskDefinition` per task: reference sources, state sources, `FinishRule`, handler kind list, `reverse_allowed`, `start_id`. |
| Mission tick loop | `uamc_mission/include/uamc_mission/task_runner.hpp:38-166`, `rule_handler.hpp:110-183`, `arbiter.hpp`, `task_policy.hpp` | One `TaskRunner<Evidence>` template does the propose, arbitrate, hold, settle and sequence steps for every task. |
| Stop target | `uamc_mission/include/uamc_mission/stop_target.hpp`, `src/stop_target.cpp` | `decide_stop_target` decides where a line is: from the camera, or from the route minus a margin. |
| Route-task path | `practice_mission.cpp:827-939` (`drive_route`); `signal_handler.hpp:42-67` (`RouteEvidence`), `:69` `SignalHandler`, `:95` `RouteFinishHandler`; `yield_handler.hpp:43`; `parking_handler.hpp`; `route_steps.cpp`; `crosswalk_route.cpp`; `roundabout_handler.cpp` (binding only) | Binds each listed kind to its features on the route, then runs them in route order. |
| Basic path | `src/basic_course.hpp/.cpp` (ROS adapter), `basic_policy.hpp:64-93` (`BasicEvidence`), `:144` `BasicPolicy`; `basic_handlers.hpp:68-132` (`StopLineHandler`, `CrosswalkHandler`, `BypassHandler`, `FinishMarkerHandler`); `bypass.hpp` | Drives on the lane camera with odometry progress. |
| Qualification path | `qualification_policy.hpp:33-75` (`ObstacleStopHandler`, `QualificationEvidence`); inline in `practice_mission.cpp:744-776, 955-971` | Lane steering plus the stopping assessment. |
| Motion authority | `uamc_authority/src/motion_authority.cpp:44-52, 97-99`; finish rules `motion_authority_finish.cpp:94-184`; reverse gate `authority_rules.hpp:103-105` | Gates every task from the same registry. |
| Localization | `uamc_localization/include/uamc_localization/route_localizer.hpp:168`, `src/course_matcher_node.cpp:38-121` | Runs only in course sessions (`practice.launch.py:599-611`). |
| Observations | Truth observer `uamc_sim/src/truth_observer*.cpp` (publishes `/perception/{signs,signals,bays,zones,landmarks}`); detectors in `uamc_perception`; Basic zones from the LiDAR region check `uamc_perception/src/stopping_assessment.cpp:103` | The same message types come from different producers. |
| Sim world and scenarios | `uamc_sim/uamc_sim/course_world.py` (all three courses), `practice_scene.py:44` (`derive_scene` for Qualification and Basic), `signal_/roundabout_/parking_/intermediate_scenarios.py`; manifests `uamc_sim/config/course_*.json` | Builds the world and each test case from the course snapshot. |
| Scorers | `uamc_bringup/uamc_bringup/scorer_core.py:357-383` (evaluator registry keyed by event kind and overlay ID); `practice_events.py`, `basic_events.py`, `signal_events.py`, `roundabout_events.py`, `parking_events.py`, `crosswalk_events.py`; scripts `uamc_bringup/scripts/score_*` | Judge each run from sim truth. |

## 2. Per-task setup

| | Qualification (`obstacle_stop`) | Basic (`basic_heat`) | `signal_junction` | `roundabout` | `parking` | `intermediate` |
| --- | --- | --- | --- | --- | --- | --- |
| Definition | `task_definition.cpp:173-184` | `:186-199` | `:201-211` | `:213-223` | `:226-237` | `:242-254` |
| Handlers | `obstacle_stop` | `stop_line, crosswalk, bypass, finish_marker` | `signal, route_finish` | `roundabout, route_finish` | `parking` | `crosswalk, signal, roundabout, parking`, sorted by route position |
| Handler classes | `ObstacleStopHandler` | the four `BasicHandler`s (`basic_handlers.cpp:385-394`) | `SignalHandler`, `RouteFinishHandler` | `YieldHandler` (`kRoundaboutYield`) | `ParkingHandler` | `YieldHandler` (×n crosswalks), `SignalHandler`, `YieldHandler`, `ParkingHandler` (`practice_mission.cpp:571-604`) |
| Evidence type | `QualificationEvidence` | `BasicEvidence` | `RouteEvidence` | `RouteEvidence` | `RouteEvidence` | `RouteEvidence` |
| Reference | lane tracker | lane tracker (bypass: its own tracker) | course reference | course reference | course reference; reverse plan in the bay frame | course reference plus the bay plan |
| Position read by handlers | none | odometry progress | route `s` | route `s` | route `s`, then odom pose | route `s` |
| Finish rule | `ObstacleBand` 0.12–0.32 m | `MarkerBand` 0.44–0.62 m | `RouteEnd` | `RouteEnd` | `BayPose` (1 cm, 8°) | `BayPose` |
| Observations | `/assessment` (scan), lane | `/perception/course_features`, `/perception/zones` (LiDAR), `/scan`, lane | `/perception/signals`, `/perception/zones` (exit), route progress | `/perception/zones` (ring) | `/perception/bays`, TF `odom`/`map` | signals, zones, bays |
| Sim cases | `qual`: nominal, operator_stop, adjacent, input_loss (`bringup/test/practice_smoke.py`) | `basic`: 6 cases (`test/basic_smoke.py`) | 7 (`signal_scenarios.py:4`) | 5 (`roundabout_scenarios.py:9`) | 3 (`parking_scenarios.py:10`) | 3 (`intermediate_scenarios.py:17`) |
| Scorer | `score_practice` + `practice_events.py` | `score_basic` (881 lines) + `basic_events.py` | `score_signal` + `signal_events.py` | `score_roundabout` + `roundabout_events.py` | `score_parking` + `parking_events.py` | `score_intermediate`, which reuses signal, roundabout and parking and adds `crosswalk_events.py` |
| Course scene | practice straight (`course_qualification.json`) | practice straight (`course_basic.json`) | Intermediate, route `task_routes` | Intermediate, case-built route | Intermediate, `parking` block | Intermediate, default route |

## 3. Consistency findings

### What the tasks already share

These mechanisms are each owned in one place:

- **One registry.** Mission, authority, the matcher, perception, the operator
  view and the launch all read `TaskDefinition`. The launch reads it through
  `tasks.json` (`task_definition.cpp:288-313`, `tasks.py`).
- **One tick loop.** All three paths instantiate `TaskRunner<Evidence>`
  (`basic_policy.hpp:159`, `qualification_policy.hpp:73`,
  `practice_mission.cpp:602`). So there are not two runners. There is one
  deep runner with three evidence types and three thin adapters.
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

**D-1. Only one handler is live at a time (cost: high, Increment 4).**
`TaskRunner` activates the next handler only when the stack is empty
(`task_runner.hpp:132`). The arbiter can resolve several proposals: the
lowest cap wins and the strongest hold wins (`arbiter.cpp:55-100`). But no
task ever gives it more than one. D1 and the plan's Increment 4 table expect
a speed-zone handler that acts *alongside* a crosswalk or signal, and
Increment 5 expects a follow handler that acts alongside everything else.
These need standing or range-activated handlers. The decision record and the
epoch rule ("a new epoch when the handler changes",
`docs/wiki/2026-12-10-increment-03-decisions.md`, T12) also assume one live
handler at a time.

**D-2. Signal and roundabout bind only one feature (cost: high,
Increment 4).** `signal_route` and `roundabout_route` keep only the earliest
match (`signal_handler.cpp:41`, `roundabout_handler.cpp:20`). Mission builds
one step for each (`practice_mission.cpp:126-139, 359-363`). The scorers
refuse anything but exactly one (`signal_events.py:64-70`,
`roundabout_events.py:56-66`). A Semifinal circuit passes several signals and
roundabouts, possibly on the same edge twice. Crosswalks already bind one
entry per pass (`crosswalk_route.cpp:13-30`, `RouteStep.binding`), which is
the pattern to copy.

**D-3. Basic and Qualification cannot drive on a route (cost: high,
Increment 4).** The Semifinal needs stop lines, crosswalks and an obstruction
bypass on one continuous circuit. Today:

- Mission picks one of three policies from the handler set. If more than one
  matches, it refuses (`practice_mission.cpp:108-118`). So a route task that
  lists `stop_line` or `bypass` throws at start.
- Basic handlers are `RuleHandler<BasicEvidence>`. They read camera
  distances and odometry, and they share `BasicRunState`
  (`basic_policy.hpp:119-132`). They cannot be placed in a
  `TaskRunner<RouteEvidence>`.
- `StopLineHandler` accepts a route expectation (`basic_handlers.hpp:74`),
  but its factory never passes one (`basic_handlers.cpp:389`). No route task
  stops at a stop line. This is T12 open item 1: no stop sign on the route.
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
Qualification and Basic, course for the rest (`task_definition.cpp:176, 189,
204, 216, 229, 245`). D4 envisaged "the lane where there is paint, the course
reference inside a junction, roundabout or bay". Route tasks steer only from
`map` and odometry through the matcher. The plan already notes that the car
needs a lateral measurement (plan, "What stage A taught"). On a lap-length
circuit this is the largest physical risk. It is invisible in the sim.

**D-5. Two crosswalk rules, two zone readers, two crosswalk scorers (cost:
medium-high; needs a rules decision).**

- *Behaviour.* Basic `CrosswalkHandler` always stops. It goes only on a clear
  view stamped after the hold began (`basic_handlers.cpp:23-27, 172-191`).
  The route `YieldHandler` goes without stopping on a fresh clear view,
  including one taken up to 1.5 m before the hold point
  (`yield_handler.cpp:20-51`, `crosswalk_route.hpp:34`). The same
  REQ-BASIC-02 crossing is treated two ways depending on the task. The
  handler kind ID `crosswalk` maps to different classes in each path
  (`task_definition.hpp:61`).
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
812-825`). The node then passes the result in as "lane steering". D1's
"reference request" in a `Proposal` was never built
(`rule_handler.hpp:60-98`). An overtake would need a third route. This is a
missing seam: the maneuver handler should hand back a path, and one tracker
call should follow it.

**D-7. Task setup is split between the registry and launch or manifest code
(cost: medium; it grows with every task).** T4 aimed to replace task-name
checks with the registry. The launch still keeps `ROUTE_TASKS` and branches
on task names (`practice.launch.py:237, 306-324, 438-455, 576-577, 610`).
The start pose is declared twice: `TaskDefinition.start_id` and the manifest
`start`. The launch passes the manifest's start to the matcher explicitly
(`:609`), so D12's "declared by the task" only applies when no parameter is
given (`course_matcher_node.cpp:64-70`). Each task's route comes from a
different mechanism: `task_routes` for signal, a case-built route for
roundabout, the `parking` block for parking, and the default route for
intermediate (`uamc_sim/uamc_sim/course_world.py:154-174`). The parking bay
is a manifest value (`practice.launch.py:576`). The matcher's
dead-reckoning gap is a launch special case for `intermediate` (`:610`).
The comment at `:600-602` still says course sessions run Qualification.

**D-8. Authority does not check the bay-pose finish itself (cost: medium, a
safety consistency gap).** `RouteEnd` and `MarkerBand` are checked
independently (`motion_authority_finish.cpp:162-163`). `BayPose` falls
through to "the scan must leave room to stop" and trusts the mission's own
check (`:111-118`, the comment at `:114-115`). Both parking and
intermediate finish on `BayPose`.

**D-9. `TaskState` is built three ways (cost: low-medium).** The route path
(`practice_mission.cpp:907-930`), the Qualification path (`:955-971`) and
Basic (`basic_course.cpp:573-633`) each build the message by hand.
`phase_id` means three different things: an archived Basic phase number
(`basic_course.cpp:32, 584`), a parking phase or `route_finish ? 1 : 0`
(`practice_mission.cpp:914-915`), or 0 for Qualification. The operator view
and the Semifinal per-event trace (REQ-COMB-03) will have to decode each.

**D-10. Duplicated scorer geometry and mission rules (cost: low-medium).**

- `parking_events.py` re-implements a rectangle (`:22-27`), a
  separating-axis overlap (`:45-53`) and a standstill window (`:56-62`) next
  to `scorer_core.footprint` and `min_separation` (`scorer_core.py:50-106`).
  `crosswalk_events.py:12` imports `overlap` from the parking module, not
  from the core.
- The scorers re-derive mission's bindings in Python:
  `signal_events.route_binding` (`:60-72`), `roundabout_events.route_entry`
  (`:56-68`), and `score_intermediate.crosswalks_before` (`:30-35`, the "not
  past the bay" rule from `route_steps.cpp:19` and
  `practice_mission.cpp:369-381`). Judging independently is good. Copying
  *which feature* to judge is a drift risk.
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
- `sim_route_driver` (`route_driver.hpp:164-175`) is a third, sim-only route
  driver, still used by `localize_sim.launch.py:64`.

## 4. Recommendations

Sizes are rough: S is under a day, M is 1–3 days and L is a week or more.
Each item names the divergence it closes.

1. **Make route features first-class handlers (D-2, D-3, D-9; L).** Grow the
   crosswalk pattern into one binder: one `RouteStep` per pass for every
   kind (signal, roundabout, stop line, finish line), and a scorer that reads
   the same per-pass list from the snapshot's `planned_route` instead of
   re-deriving it. Then port Basic's stop line and finish to `RouteEvidence`
   handlers that read `decide_stop_target` with both camera and route
   distances. Keep the straight Basic scene as a regression case on a route.
   This also removes the three-way policy choice in
   `practice_mission.cpp:108-118`.
2. **Allow concurrent constraint handlers (D-1; M).** Add standing handlers
   (live for the whole run, such as a speed zone or follow) next to the
   sequenced ones in `TaskRunner`. Define the epoch and handler fields for
   more than one live handler before Increment 4.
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
