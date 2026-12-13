# Analysis of the Increment 3 architecture review and the post-T12 plan

Read-only analysis written on 2026-12-13 against `inc3-stage-c` at `b007b1f`.
Nothing was built, run or edited. It checks
[the architecture review](2026-12-13-increment-03-task-architecture.md)
(findings D-1 to D-11, written at `ce33c21`, updated at `9aa8a01`/`10e604e`)
and [the post-T12 plan](../plans/2026-12-13-post-t12-task-architecture.md)
(tickets AR0 to AR9) against the code at HEAD. The goal is a
**simplification, not a rewrite**: the smallest change per finding, with the
fewest checks. Source paths are relative to `ros2_ws/src/` unless they start
with `docs/` or `scripts/`. Line numbers are at `b007b1f`.

**Words used.** A *module* is code with an interface (what a caller must know)
and an implementation. A *seam* is a place where behaviour can be swapped
without editing the caller; an *adapter* is what plugs into it. *Locality*
means a change stays in one place. *Consolidate* means one copy replaces two
or more. *Rescore* means running a scorer offline on a saved recording
(7 s, no build; see
[sim feedback speed §2](../../wiki/2026-12-13-sim-feedback-speed.md#2-what-can-be-checked-without-gazebo)).

## 1. Summary

1. **Two of the review's three T12 items are resolved, and its §4 is stale.**
   The stop sign (route `kind: stop` lines, `6604499`, `e2c6871`) and the static
   obstruction (`6ae8d78`..`54bf2dc`) are now on the Intermediate route and
   scored. One `intermediate nominal` sim passed at `54bf2dc`. The red-light
   hold is coded (`9aa8a01`). A permission-loss bug in the signal handler is
   still present (D-entry note under §4 below).
2. **D-3 is largely resolved for REQ-ROUTE-05 by T12, but T12 added
   duplication.** `RouteBypassHandler` copies Basic's `BypassHandler` phase
   machine, and `stop_line_routes` copies `crosswalk_routes`. These are the
   main things to consolidate.
3. **The coordinator's "AR1, AR3, AR4 simplify" claim is only partly true.**
   As written, AR1 and AR3 each add an interface (a resolved-settings record, a
   maneuver-reference seam). AR4 adds a combined-recording proof. Each has a
   smaller version that removes code (§3). AR2, AR5, AR6 and AR7 add
   features. AR8 is car work and AR9 is a gate.
4. **Five findings are later-heat or car work and should be deferred with a
   one-line guard or note:** D-1 (speed zones, Semifinal), D-2 (repeat visits,
   Semifinal), D-4 (lane source, car C4), D-8 (authority bay check, before
   physical parking), and the full D-6 seam (overtake, Finale). No current REQ
   for Intermediate in simulation needs them. A cheap guard closes the silent
   failure in D-2 now.
5. **The trimmed plan is four small groups and one final sim** (§4). It removes
   roughly 250 to 350 lines and adds about 60, against the plan's L+L+M×5
   sizes. Group A (scorer consolidation) needs only a rescore and pytest. Only
   group C touches driving code and needs a sim.

## 2. Per finding (D-1 to D-11)

Each entry gives what the finding says, whether it is true at HEAD, the
simplest change, and the minimum re-test.

### D-1 · Concurrent rules within and across route steps

- **Says:** route steps ran one at a time. Constraints that must outlive a step,
  such as a speed zone or following, have no home.
- **At HEAD:** partly resolved by `9aa8a01`. `route_sequence` sets
  `with_previous` (`uamc_mission/src/route_steps.cpp:19-20`), and
  `TaskRunner::activate_next` makes joined steps live together
  (`include/uamc_mission/task_runner.hpp:155-165`). Standing constraints still
  do not exist: every handler is in the one sequenced `HandlerStack`.
- **Simplest change:** none now. The arbiter already takes the minimum speed
  cap across proposals (`src/arbiter.cpp`). A speed zone would be one extra
  handler held in a second, always-live `HandlerStack` in `TaskRunner`, about
  20 lines. Build it with the first speed-zone overlay field. No course has one
  yet, and the organiser's bus-lane and fog rules are still due.
- **Re-test:** nothing now. **Defer to the Semifinal plan** (REQ-COMB-02).
  Record the 20-line design there.

### D-2 · Signal and roundabout bind only one feature

- **Says:** `signal_route` and `roundabout_route` keep the earliest match. A
  route with two passes would silently ignore the second.
- **At HEAD:** still true. See `src/signal_handler.cpp:40-42` and
  `src/roundabout_handler.cpp:20-22`. Mission builds one step each
  (`src/practice_mission.cpp:382-390`). The scorers refuse anything other than
  exactly one: `uamc_bringup/signal_events.py:65-77` and
  `roundabout_events.py:56-69`. Crosswalks and stop lines already bind one
  entry per pass (`src/crosswalk_route.cpp:23-58`).
- **Simplest change now (guard):** in both binders, count passes with
  `path.s_of_edge_offset(...)` and throw when there are two or more ("repeat
  visits not supported"). Mission and scorer then agree and nothing is
  silently skipped. This is about 10 lines and one unit case in
  `test/test_route_steps.cpp` or the handler tests.
- **Later (Semifinal):** return a vector per pass, as `crosswalk_routes` does,
  and fold all four binders into one `route_passes` helper. That is a
  consolidation, but it needs a two-pass fixture route that no current task
  drives.
- **Re-test:** `test-ros.sh --incremental --packages-above uamc_mission`. No sim
  is needed: the current routes have one pass, so behaviour is unchanged.

### D-3 · Basic and Qualification lane-based; route bypass open

- **Says:** Basic events could not run on a route. Mission refuses mixed
  policies. Basic handlers cannot run in a `TaskRunner<RouteEvidence>`.
- **At HEAD:** the requirement gap is closed by T12. The route stop line uses
  `YieldHandler` with `full_stop`
  (`src/yield_handler.cpp:40-50`, `src/practice_mission.cpp:693-697`). The
  route bypass is `RouteBypassHandler` (`src/route_bypass.cpp:145-264`), and
  Intermediate lists `Bypass` (`uamc_task/src/task_definition.cpp:124-126`).
  Several things remain true:
  - the three-way policy split (`src/practice_mission.cpp:110-123`);
  - Basic refused on course scenes (`uamc_bringup/launch/practice.launch.py:345-346`);
  - the straight-X Basic scorer (`uamc_bringup/basic_events.py:46-50`).
- **New duplication from T12:**
  - `RouteBypassHandler::propose` repeats `BypassHandler::propose`
    (`src/basic_handlers.cpp:212-300`): the same phases, the same 0.10 m bumper
    margin, the same `clear_after_hold` test, the 3.0 m length cap, and
    0.10/0.06 m/s speeds kept as separate constants.
  - `approach_speed` is already shared (`include/uamc_mission/rule_handler.hpp:63-66`).
- **Simplest change:** extract the shared departure test into one free function:
  "obstacle at the hold distance, clear since the hold began, length in
  (0, 3] m, steering present". Both handlers call it, and the speed constants
  move into one place. About 30 lines are removed. Do not port Basic onto the
  route: that is a rewrite and puts Basic's proven results at risk.
- **Re-test:** mission unit tests (`test_route_bypass.cpp`, the Basic handler
  tests), then in the final sim batch `test-sim.sh basic` and `intermediate
  --cases nominal`. Both are owed anyway: the stage C close note lists Basic
  as not re-run after `2e775f0`.
- **Can be dropped:** yes. No REQ depends on it. It only reduces copy drift.

### D-4 · Route tasks never use the lane tracker

- **Says:** route tasks steer only from `map` and odometry.
- **At HEAD:** true. All route tasks declare `CourseReference` only
  (`uamc_task/src/task_definition.cpp:81,93,106,122`), and `drive_route` tracks
  the course reference only (`src/practice_mission.cpp:970-988`).
- **Simplest change:** none in code. Whether lane evidence is needed, and as a
  steering source or only as a lateral correction, is a C3/C4 car question.
- **Re-test:** none. **Defer to the car (C4, AR8).** Drop AR7's sim build
  unless C4 data shows that it is needed.

### D-5 · Two crosswalk rules, two zone readers, two crosswalk scorers

- **Says:** Basic always stops at a crosswalk, while route crosswalks may pass on
  a fresh clear view. The two readers interpret zones differently, and the
  scorers are separate.
- **At HEAD:**
  - **Rules:** still true. Basic: `src/basic_handlers.cpp:23-27, 172-191`.
    Route: `src/yield_handler.cpp:20-39` with a 1.5 m window
    (`include/uamc_mission/crosswalk_route.hpp:34`). A third rule now exists,
    the route stop line's full stop (`yield_handler.cpp:40-50`). It equals
    Basic's crosswalk semantics: stop, then go on a clear view stamped after
    the hold began.
  - **Readers:** still true. Basic uses `find_zone` and casts `occupancy` to the
    coverage value (`src/basic_course.cpp:111-118, 315-324`). The route path
    uses `zone_observation` (`include/uamc_mission/signal_observations.hpp:20-49`).
    For Basic's only producer the two give the same answer: the LiDAR region
    check sets `meta.valid`, `confidence = 1` and `coverage = 1` whenever the
    zone is known (`uamc_perception/src/stopping_assessment.cpp:200-211`). The
    numeric values of `ZoneState` and `Coverage` are pinned equal
    (`uamc_interfaces/msg/ZoneState.msg:1-5`, `uamc_assessment/assessment.hpp:35`).
  - **Scorers:** still separate (`basic_events.py` and `crosswalk_events.py`).
    They judge different geometry (straight X compared with the overlay
    rectangle).
- **Simplest change:**
  - **Rule:** this needs a user decision, not code. The plan's direction is
    right: keep both policies, because REQ-BASIC-02 allows passing on fresh
    clearance and Basic's stop is stricter. Ask the user once and record the
    answer in the decisions log.
  - **Readers:** replace Basic's `find_zone` and cast with `zone_observation`,
    keeping Basic's own stamp. Move `ZoneEvidence` and `zone_observation` to a
    route-neutral header (see D-11). This removes about 10 lines and gives one
    reader.
  - **Scorers:** leave them separate. They judge different geometry, and
    merging them would make the archived Basic scorer depend on the overlay.
- **Re-test:** the Basic unit tests plus a new reader case (partial, invalid and
  duplicate zone). `test-sim.sh basic` in the final batch. Do not run the
  scorer-compat check (no scorer changes).

### D-6 · Maneuver paths reach the tracker by different routes

- **Says:** the bypass carries steering in its evidence. Parking is
  `dynamic_cast` and then tracked by the node.
- **At HEAD:** changed, and now three paths:
  - Basic bypass: `BasicEvidence.bypass_steering_rad` (`src/basic_handlers.cpp:258-280`).
  - Route bypass: `RouteEvidence.bypass_steering_rad`, filled by
    `RouteObstruction` through a callback (`src/practice_mission.cpp:458-484`)
    after a `dynamic_cast` to `RouteBypassHandler` (`:1002-1006`).
  - Parking: `dynamic_cast` to `ParkingHandler`, then `parking_reference` →
    `track_path`, passed as the runner's fallback steering (`:959-969`, `:920-933`).
  - `drive_route` also ignores `tick.arbiter.steering_rad` and re-selects the
    bypass steering by hand (`:1009-1012`), even though the arbiter already
    picks the path owner's steering (`src/arbiter.cpp:98-103`).
  - Route tasks also drop the hold-steering freeze. Basic and Qualification
    apply `decision.hold_steering_rad` (`:882`, `basic_course.cpp:570`), but
    `drive_route` does not (`:1024`).
- **Simplest change now:**
  1. Publish `decision.hold_steering_rad.value_or(tick.arbiter.steering_rad)`
     in `drive_route` and delete the manual override at `:1009-1012`. After
     this, one place chooses the steering for every task.
  2. Add `template<class T> const T * TaskRunner::live_as()`, which returns
     null after a fault, so both casts and their fault guards collapse into one
     line each.

  This removes about 10 lines and adds about 6. Behaviour stays the same
  except that a route hold now freezes steering as Basic's does, which is
  intended. The full maneuver-reference seam (AR3) has two real adapters, so
  by the codebase-design rule it is a real seam. But the route bypass couples
  scan checking and reference building inside `RouteObstruction`, which was
  validated by one sim run. **Defer the seam to the Finale plan**, where
  overtake is the third adapter and justifies the rework.
- **Re-test:** mission unit tests, then `intermediate --cases nominal` and
  `parking` in the final batch (the steering path changed).

### D-7 · Task setup split between the registry and launch or manifest

- **Says:** launch branches on task names, and the start, route, bay and
  matcher tuning come from several places.
- **At HEAD:** still true.
  - `ROUTE_TASKS` is at `uamc_bringup/launch/practice.launch.py:237`.
  - Each task has its own case-validation block (`:306-324`) and its own
    observer branch (`:438-455`).
  - `parking_bay` is passed by task name (`:576-577`), and
    `dead_reckoning_after_m: 13.0` is set only for `intermediate` (`:610`).
  - The stale comment "the task is Qualification" is at `:600-602`.
  - Each route comes from a different mechanism (`uamc_sim/course_world.py:150-174`).
  - **New fact:** `TaskDefinition.start_id` (`uamc_task/task_definition.hpp:101-104`)
    is dead at runtime. Both launches always pass `start_id` explicitly
    (`practice.launch.py:609`, `localize_sim.launch.py:61`), so the matcher's
    fallback (`uamc_localization/src/course_matcher_node.cpp:64-73`) never
    runs.
- **Simplest change:**
  - Replace the four case blocks and four observer branches with one table:
    `task → (scenario module, default case, settings key)`.
  - Replace `ROUTE_TASKS` with a `route` flag exported in `tasks.json`
    (true when `start_id` is non-empty).
  - Move `parking_bay` and `dead_reckoning_after_m` into the manifest's
    per-task block, beside `task_routes`, and read them generically.
  - Fix the comment.

  This keeps D12 (the task declares the start) by making the registry's
  `start_id` the default, with the manifest or case able to override it. Net
  effect: about 40 lines removed from the launch, about 15 added.
- **Re-test:**
  - `uamc_bringup` launch and pytest (the existing launch tests and
    `test_task_registry.py`).
  - Add one case that checks the effective start, route and bay for each route
    task match today's values.
  - `test-sim.sh course` (teleport smoke).
  - The final `intermediate nominal` covers the launch for real.
  - Skip the separate per-mode sims unless the effective-settings test shows a
    difference.

### D-8 · Authority does not check the bay-pose finish

- **Says:** `BayPose` falls through to "the scan leaves room to stop" and
  trusts the mission.
- **At HEAD:** still true. See `uamc_authority/src/motion_authority_finish.cpp:111-118`
  (comment at `:114-115`) and `:162-163`. Authority does not depend on
  `uamc_mission`, where `check_bay_pose` lives
  (`include/uamc_mission/parking_plan.hpp:88-98`).
- **Simplest change:** move `check_bay_pose` and its small types to
  `uamc_course`, which is a consolidation. Then add a `finish_bay` check in
  authority beside `finish_route`, using a TF `map→base_link` lookup and the
  assigned bay. That is about 100 lines plus tests, and it adds code.
- **Why defer:** IF-RUN makes the mission own the result and "apply the
  parking finish criteria through that path"
  (`docs/design/interface-control.md:288-292`). In simulation the scorer
  already verifies the bay pose from truth (REQ-DEV-03). Reverse parking is
  sim-only until C1 (`task_definition.cpp:101`).
- **Re-test:** none now. **Defer to before physical parking (C1/C2).** Keep AR6
  as written for that point.

### D-9 · `TaskState` built three ways

- **Says:** the route, Qualification and Basic paths each fill the message by
  hand, and `phase_id` means three things.
- **At HEAD:** still true. Route: `src/practice_mission.cpp:1025-1048`.
  Qualification: `:1073-1089`. Basic: `src/basic_course.cpp:573-633`.
- **Simplest change:** add one helper to `src/task_state_publisher.hpp`. It
  fills identity, handler, phase, the state enum from `TaskDecision`, hold,
  progress and reason. Each path then adds only its own fields. Document the
  three `phase_id` meanings in `TaskState.msg` comments. This removes about 20
  lines. The recorded format is unchanged, so no replay compatibility work is
  needed.
- **Re-test:** mission unit tests plus `mission_authority_contract_test`.
  `test-sim.sh qual` and `basic` in the final batch (Basic's epoch must not
  move). Skip scorer-compat: `score_basic` reads `BasicStateV2` or `TaskState`
  fields that are unchanged.
- **Can be dropped:** yes (no REQ).

### D-10 · Duplicated scorer geometry and mission rules

- **At HEAD:** still true, and grown by T12.
  - `overlap` and `rectangle` live in `parking_events.py:22-54`, and are
    imported by `crosswalk_events.py:12` and `route_events.py:16`.
  - Truth samples are sorted by hand in about 10 places (`grep "sorted((stamp(m.header)"`).
  - Footprint corners are recomputed in `signal_events.py:28-30`,
    `crosswalk_events.py:80, 124` and `route_events.py:26-29`.
  - The binding is re-derived in `signal_events.route_binding` (`:65-77`),
    `roundabout_events.route_entry` (`:56-69`) and
    `score_intermediate.crosswalks_before` (`:42-47`).
  - The parking cutoff is the first bay landmark (`score_intermediate:94`),
    while mission uses the inspect point (`src/practice_mission.cpp:404-418`).
  - `CROSSWALK_RELEASE_WINDOW_M = 1.5` appears in `score_intermediate:21` and in
    `crosswalk_route.hpp:34`. Four more mission numbers are copied at
    `score_intermediate:25-30`.
- **Simplest change:**
  - Move `truth_samples`, `car_corners`, `rectangle` and `overlap` into
    `scorer_core.py` and delete the local copies.
  - Record the mission's release window and bypass numbers in the session
    settings, where `limits` already lives, and have `score_intermediate` read
    them, falling back to the constants for older recordings.
  - Leave the binding re-derivation alone. A scorer that derives the binding
    itself from the snapshot is the independence REQ-DEV-03 asks for. The D-2
    guard makes both sides refuse repeat visits identically.
  - Removes about 60 to 80 Python lines.
- **Re-test:** rescore the saved `nominal` bag before and after; `score.json`
  must be byte-identical. Run the scorer pytest by hand (§5 rung 2 of the
  ladder), then `test-ros.sh --incremental --packages-above uamc_bringup`. Do
  not touch `basic_events.py` or `practice_events.py`, so `test-scorer-compat.sh`
  can be skipped. If they are touched, run it.

### D-11 · Locality nits

- **At HEAD:**
  - `RouteEvidence`, `ZoneEvidence` and `RouteFinishHandler` are still in
    `include/uamc_mission/signal_handler.hpp:34-123`.
  - `roundabout_handler.hpp` holds only a binding and some wording.
  - `RouteEvidence.stop_line_m` is never filled on route tasks
    (`signal_handler.hpp:44`; `drive_route` at `:945-1006` does not set it), and
    `YieldHandler` passes `std::nullopt` (`src/yield_handler.cpp:15`).
  - `sim_route_driver` is still used by `localize_sim.launch.py` →
    `test-sim.sh localize`, whose wrong-start rejection check is unique.
- **Simplest change:**
  - Move the route types to `route_evidence.hpp`, a header-only move.
  - Delete the unused `stop_line_m` field from `RouteEvidence` and pass
    `std::nullopt` in `SignalHandler` as `YieldHandler` already does. The
    camera branch stays for Basic.
  - Fold `roundabout_route` and `kRoundaboutYield` into the same file as the
    other route binders (`crosswalk_route.*`), renaming it to `route_bindings.*`.
  - Keep `sim_route_driver`.
- **Re-test:** compile plus the mission unit tests. No sim (no behaviour change).

## 3. Tickets AR0 to AR9: simplify or add?

| Ticket | As written | Evidence | Real size | Trimmed version |
| --- | --- | --- | --- | --- |
| AR0 | Docs, neither | Reconciliation and evidence pinning. The stage C close note plus this page already do most of it. | 1–2 doc files | Tick it with the close note and this page. |
| AR1 | **Adds** (net) | A new resolved-settings record, recorded effective values, and conflict tests for start, route and bay. Removes `ROUTE_TASKS` and the special cases. | ~4 files, +120/−50 | Group B: tables and a manifest block only, net −25 lines (D-7). |
| AR2 | **Adds** | Visit identity, a resolved event list carried into recording and scoring, a two-pass fixture, and compatibility with older recordings. | ~10 files, +400 (L) | Guard only now (D-2, ~10 lines). Full version goes to the Semifinal plan. |
| AR3 | **Adds a seam**; consolidates two paths | A new maneuver-reference interface; bypass and parking become adapters. The route bypass needs `RouteObstruction` reworked. | ~6 files, +150/−80 | Group C: arbiter steering, hold freeze and `live_as` (D-6). The seam goes to the Finale plan. |
| AR4 | Mixed | Shares rule logic (consolidates) but also requires a new combined recording with a stop, crossing and bypass, and new refusal verdicts. T12 already produced that recording (`54bf2dc` nominal). | ~6 files, +100/−80 | Groups A and C: shared bypass departure test, one zone reader, route types moved (D-3, D-5, D-11). |
| AR5 | **Adds** | A new constraint lifetime in `TaskRunner`, a speed-zone overlay, a scorer, and trace work. | L | Semifinal plan. Only the D-9 helper now. |
| AR6 | **Adds** | Authority TF, bay assignment and a new finish check. | ~5 files, +150 | Defer to before C1 parking. |
| AR7 | **Adds** | A lane source on route tasks with a handoff. | M | Defer until C4 data exists. |
| AR8 | Car | C4 drive. | Car | Unchanged (umbrella plan C4). |
| AR9 | Gate | Clean build and all sim modes. | M | The final batch in §4 only. |

**Overlaps and ordering problems in the plan**

- AR4 depends on AR2 "for resolved event scoring", but the scoring T12 needed
  now exists without AR2 (`route_events.py`, `score_intermediate:89-107`). That
  dependency can be dropped.
- AR4 and AR6 both claim the scorer geometry part of D-10. Do it once (group A).
- AR4 and AR7 both claim D-11. The D-11 items are header moves that need no
  lane work (group C).
- AR5 is the only owner of D-9, but D-9's consolidation does not need speed
  zones.
- AR9 asks for `test-sim.sh all` plus every route mode plus replay. That is the
  full gate the user skipped at stage close. Re-adding it to a simplification
  is scope creep; §4 picks the minimum set.

## 4. Trimmed, ordered plan

Each group fits one focused worker. Run the checks in ladder order (rescore,
pytest or ctest with `--incremental`, then one sim batch at the end). Reuse
one install across sim modes.

| # | Group | Findings | Files | Removes / adds | Depends on | Checks |
| --- | --- | --- | --- | --- | --- | --- |
| A | **Scorer consolidation.** Move `truth_samples`, `car_corners`, `rectangle` and `overlap` to `scorer_core.py`; delete copies. Record the release window and bypass numbers in the session settings; `score_intermediate` reads them with a fallback. | D-10 | `scorer_core.py`, `parking/crosswalk/route/signal_events.py`, `score_intermediate`, `practice.launch.py` (settings) | −60 to −80 / +20 Python | none | Rescore the saved nominal bag (byte-identical); scorer pytest by hand; `test-ros.sh --incremental --packages-above uamc_bringup`. |
| B | **Launch setup by table.** Tables for case and observer per task; a `route` flag from `tasks.json`; `parking_bay` and matcher gap from the manifest per-task block; fix the stale comment. Registry `start_id` is the default, manifest or case overrides. | D-7 | `practice.launch.py`, `uamc_task` (`registry_json`, `tasks.py`), `course_intermediate.json` | −40 / +15 | none (parallel with A) | Bringup launch tests plus one effective-settings case per route task; `test-sim.sh course`. |
| C | **Mission consolidation.** (1) `drive_route` publishes the arbiter's steering with the hold freeze; delete the override. (2) `TaskRunner::live_as<T>()`. (3) Shared bypass-departure test and speed constants for both bypass handlers. (4) `zone_observation` for Basic. (5) `TaskState` base helper. (6) Route types to `route_evidence.hpp`; drop `RouteEvidence.stop_line_m`; route binders in one file. (7) D-2 guard: throw on a second signal or roundabout pass. | D-2 (guard), D-3, D-5 (reader), D-6 (small), D-9, D-11 | `practice_mission.cpp`, `task_runner.hpp`, `route_bypass.*`, `basic_handlers.*`, `basic_course.cpp`, `signal_handler.*`, `yield_handler.cpp`, `roundabout_handler.*`, `crosswalk_route.*`, `task_state_publisher.*`, `TaskState.msg` (comments only) | −150 to −200 / +40 C++ | none; split into C1 (1, 2, 5, 6, 7) and C2 (3, 4) if one worker is too much | `test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 4`, with new unit cases for the guard and the zone reader. |
| D | **Decisions and deferrals (docs only).** Ask the user the crosswalk rule (D-5). Carry D-1, D-2 (full), D-6 (seam) and AR5 to the Semifinal and Finale plans; D-8 and AR6 to before C1; D-4, AR7 and AR8 to C4. Tick the review-finding checklist. | D-1, D-4, D-5 (rule), D-8 | decisions log, post-T12 plan, umbrella plan | docs | A–C | none |
| E | **One final sim batch** on one incremental install: `test-sim.sh qual`, `basic`, `intermediate --cases nominal`, `parking`. Optionally `signal` (it also covers the signal handler fix below). | all touched | — | — | A–C | As listed. Skip `all`, roundabout, replay and scorer-compat unless a group touched their inputs. |

**Optional, separate from the D entries:** fix the signal handler
permission-loss transition (§5 item 1). It is a one-line change to commit entry
at the hold point instead of the line, plus one unit case. It is not a D entry
but is a safety-relevant T12 residual. If done, include `signal` in batch E.

**What the user could drop without losing a REQ:** groups A, B and C in full,
because no REQ depends on them. They reduce copy drift and future cost. Of
group C, items (3) and (5) are the least valuable. The D-2 guard (C7) is worth
keeping: it turns a silent wrong behaviour on a future route into a clear
refusal. Group D (decisions) is cheap and should stay. Batch E is only needed
if C runs. A and B alone need no sim beyond `course`.

## 5. Wrong, stale or contradicting items

1. **Review §4 is stale.** The stop sign is resolved: `kind: stop` lines
   `sl_junction_north` and `sl_bottom_road`
   (`uamc_course/test/data/practice_intermediate_section_overlay.yaml:57-58`,
   `e2c6871`) and the `route_stop_line` verdict (`uamc_bringup/route_events.py:110-165`).
   The static obstruction is resolved by `6ae8d78`..`54bf2dc` and
   `route_obstruction` (`route_events.py:176`).

   The signal permission-loss transition it describes is **still present**
   (`src/signal_handler.cpp:61-79`). `entered_` is set only when the front
   reaches the original line, while the hold point is short of the crosswalk.
   A loss of green between the two makes the car hold on the crossing.
   `YieldHandler` has the same shape for a stop line held short of a
   crosswalk (`yield_handler.cpp:11, 55`). No signal sim has run since
   `2e775f0`.
2. **The plan's status line is stale.** It says "T12 fixes are underway" with a
   `10e604e` snapshot. T12 closed at `54bf2dc`/`b007b1f`.
3. **`verification-validation.md:158-161` is stale.** It says the detector
   "misses the sign targets" and that the route lacks the stop-sign and
   obstruction events. Both were superseded on 2026-12-13 (the verified
   detector page and T12). `README.md` status (dated 2026-12-12) also predates
   the stage C close. A docs pass should fix these; this page does not edit
   them.
4. **D-6's text is out of date.** The route bypass is now a third steering path
   (`practice_mission.cpp:1002-1012`). The review predates `6ae8d78`.
5. **D-7 misses one point.** `TaskDefinition.start_id` is never used at runtime
   (§2 D-7), so D12's "declared by the task" is currently true only in the
   docs.
6. **AR1's scope runs against D12 and IF-COURSE.** Its "record the effective
   start, route, bay" overlaps REQ-RUN-01 and REQ-DEV-04, which the session
   settings already cover (`course` block in `course_scene`,
   `practice.launch.py:253-264`). Only the bay and matcher gap are missing
   there. Adding them to the settings is enough.
7. **D-8 and AR6 overstate the design gap.** IF-RUN gives finish criteria to the
   mission, and only the `/authority/complete_run` row
   (`interface-control.md:476`) asks authority for "independent finish proof".
   The two lines should be reconciled when AR6 is picked up. Until then the
   sim scorer is the independent check.
8. **AR9 re-adds the full gate the user waived.** Its checklist (clean
   `test-ros.sh`, `test-sim.sh all` plus every route mode, replay) is the gate
   the user explicitly skipped on 2026-12-13. Keep it for the next merge to
   `increment-3` that changes driving code, not for each group.
9. **The return tolerance gap stays open.** The mission uses 0.06 m and the
   scorer 0.08 m (`score_intermediate:28-30`), with no design basis. Group A
   records the mission value in the session settings, which makes the
   difference visible, but does not settle it.

## Evidence

- Source at `b007b1f` (`inc3-stage-c`). Diff since the review baseline:
  `git diff --stat ce33c21 HEAD -- ros2_ws/src` (71 files, +2,837/−97).
- [Stage C close](../handoffs/2026-12-13-increment-03-stage-c-close.md) ·
  [Stage C part 2](../handoffs/2026-12-13-increment-03-stage-c-part-02.md) ·
  [Sim feedback speed](../../wiki/2026-12-13-sim-feedback-speed.md) ·
  [BFMC comparison](../../wiki/2026-12-13-bfmc-reference-comparison.md) ·
  [Decisions log](../../wiki/2026-12-10-increment-03-decisions.md)
- Not checked: no build, test or sim was run. Line estimates come from reading
  the code, not from a diff.
