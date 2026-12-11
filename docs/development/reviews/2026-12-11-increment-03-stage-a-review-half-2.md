# Increment 3 Stage A review, half 2 (T1, T2, T6a–c, T5, O1)

**2026-12-11 | Fixed point `dee1962`, HEAD `d81fcbb` on `increment-3`. Findings are scoped to the files touched by a415a3a (T1), 42a7c93 (T2), d901be7 (T6a), c35f454 (T6b), 58d1e1c (T6c), 7d8256d (T5) and d81fcbb (O1).**

This is the second half of Stage A's two-part Opus review, as the
[Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md#definition-of-done-every-ticket)
asks. It covers the course foundations:

- T1: course model
- T2: reference builder
- T6a–c: sim world, truth observer and scorer core
- T5: course matcher
- O1: operator course view

[Half 1](2026-12-11-increment-03-stage-a-review-half-1.md) covered T3b and T4 and their fixes (`d4f7f93`). It is not repeated here, except where these tickets meet it.

This was a read-only review. No code was changed, and no build or sim was run.

## Method

The `code-review` skill ran two fresh sub-agents in parallel.

- **Standards** read:
  - AGENTS.md and the root and docs READMEs
  - the workspace README and the testing guide
  - `docs/design/` (architecture, interface control)
  - the touched package READMEs
  - the skill's smell baseline
- **Spec** read:
  - plan rows T1, T2, T5, T6 and O1, the scope rules, the definition of done and the later-increments table
  - decisions D2, D3, D8, D10, D11 and D12, and the implementation-log entries for S1, S2, T1, T2, T6a–c, T5 and O1, all on the [decisions page](../../wiki/2026-12-10-increment-03-decisions.md)
  - the Stage A ownership page

The user asked for extra weight on six things:

- elegance and simplicity
- one owner per idea
- keeping sim-only code off the car
- complete recording and replay lists
- the known findings
- fit for T7–T12 and Increments 4–5

The lead reviewer checked these claims against the code:

- `RouteLocalizer::map_from_odom`, and where the matcher calls `start()`
- the scorer's landmark source and how it reads the manifest
- the two copies that turn a landmark into `s`
- the operator's and the world writer's roundabout and junction geometry
- the guards on the sim-only nodes
- the `replay_smoke.py` loop exit
- the hard-coded course manifest

The two axes are kept separate, as the skill requires. Findings are ranked:

- **must-fix:** bugs, behaviour changes or contract breaks
- **should-fix:** design or simplicity problems that later tickets would fight
- **nit**

Paths are under `ros2_ws/src/` at `d81fcbb`.

**Worker gate evidence (not rerun here).** All of it is under `~/.local/state/uamc/rewrite-delivery/increment-03-evidence/{T5,T6c,O1}/`.

- **T6c:**
  - `test-sim.sh all` passed 10 of 10.
  - `test-scorer-compat.sh` matched 13 of 13.
  - The course smoke passed on its second attempt. The first attempt failed a signal-state assertion (`course-attempt1-fail.log`).
- **T5:**
  - `test-ros.sh`: 1765 tests, 0 failures.
  - `localize-final` passed.
  - A course replay ran.
- **O1:**
  - `test-ros.sh`: 1787 tests, 0 failures.
  - quick: 2 of 2.
  - Course replay exited 0.

## Verdict

The ownership rule mostly holds.

- **Course files:**
  - Only `uamc_course` reads them. Graphml goes through tinyxml2, the overlay through yaml-cpp, and SHA-256 through OpenSSL.
  - The Python world writer gets the snapshot from the `course_export` executable.
  - The operator reads the exported `course_view.json`.
  - The truth observer, matcher, scorer and operator do not re-parse course sources.
- **One arc-length type:** T2's `ArcLengthPath` is used by T5, the truth observer and the sim route driver. Each gets its path from `plan_route_reference`.
- **Registries:** there is one task registry (`uamc_task`) and one evaluator registry (`scorer_core.EVALUATORS`).
- **Car launch:** it refuses course scenes.
- **Sim-only nodes:** the truth observer and the sim route driver refuse to start without a Simulation session and `use_sim_time`.

The weak spots are where geometry derived from the course escaped `uamc_course`:

- the roundabout centre and junction detection, in two copies that disagree
- landmark → `s`, in two copies that disagree on a loop
- landmark poses, which Python owns

The T5 matcher works for the stage A check. But its `map → odom` absorbs heading wobble on every tick, and it starts at construction rather than at Arm. T9–T11 would build on both.

The scorer is a good seam (`@evaluator`, `Ledger`, per-event verdicts). But it scores driving from the perception topic and from the installed manifest, not from the recording. Both will bite at T12.

There are no must-fix findings.

## Known findings (verified)

| Finding | Result |
| --- | --- |
| T2 refuses movements at 14 nodes | **Confirmed.** Keep-right refuses 15 movements at 14 nodes. Keep-left refuses 13 at 13. The real-graph test prints the list but pins no count (`uamc_course/test/test_reference.cpp:421-430`). It blocks the Semifinal circuit at 199/200 and 242/262 (REQ-COMB-01). |
| T5 assumes lateral `d` comes from the lane | **Confirmed.** The node subscribes only to odometry and `/perception/landmarks` (`uamc_localization/src/course_matcher_node.cpp:100-105`). After `lateral_valid_travel_m`, `d` and `psi` are zeroed (`uamc_localization/src/route_localizer.cpp:178-183`). |
| Snap smoothing is deferred, and `map → odom` jumps at snaps | **Confirmed, and wider than stated.** `map → odom` also moves on every tick between snaps (Spec S1). |
| `replay_smoke.py` early-exit race | **Confirmed**, introduced in c35f454 (Spec S6). |
| Flaky timing tests: `PacedRun.QEndsTheRunCleanlyAtAPause`, `mission_nav2_host_test DoesNotHoldOnAStaleLane`, `mission_authority_contract_test sustained_basic_bypass` | **Not caused by these tickets.** None of the seven commits touches those tests or the code under them. They belong to the half-1 and earlier work. |

## Standards

### Must-fix

None.

### Should-fix

**S1. Course geometry is computed outside `uamc_course`, and the copies disagree.**

- **Where:**
  - roundabout centre:
    - `uamc_sim/uamc_sim/course_world.py:179` (`_fit_circle`, a least-squares circle fit)
    - `uamc_operator/src/course_model.cpp:50-69` (mean of the ring's nodes)
  - junction detection (three or more co-located nodes, rounded to mm):
    - `course_world.py:270-297`
    - `course_model.cpp:71-93`
  - edge offset → x/y: `CourseWorld.point_on`, `course_world.py:251`
- **What:**
  - On an unevenly spaced ring, the two centres differ, so the operator's ring is not the simulator's ring.
  - Landmark poses exist only in Python. The C++ truth observer and the operator read them back from the world index that Python writes.
- **Why:**
  - One owner per idea (ownership page): T1 owns course geometry.
  - T10 (roundabout occupancy) and T11 (bays) need these values in C++, in the car's code. They would add a third copy.
- **Fix:**
  - Add `junctions()`, `roundabout_geometry()` (centre and radius) and `landmark_pose(id)` to `CourseSnapshot`.
  - Export them from `snapshot_to_json`.
  - Have `course_world.py` and `course_model.cpp` read them, and delete both local copies.

**S2. The sim guard is copied, and one sim-only node has none.**

- **Where:**
  - `uamc_mission/src/sim_route_driver.cpp:38-49` re-implements the Simulation check inline with yaml-cpp.
  - `uamc_sim/src/session_guard.cpp:26-28` hard-codes "the truth observer is simulation only".
  - `uamc_sim/uamc_sim/light_scheduler.py` has no session or `use_sim_time` guard at all.
- **Why:** D11 asks that sim-only nodes refuse to start outside a sim. Two copies drift. The light scheduler is protected only by the launch file that starts it.
- **Fix:**
  - Make `require_simulation_session(node_name, path)` generic, in a package both nodes can depend on.
  - Call it from the observer and the driver.
  - Give the light scheduler the same check: session file plus `use_sim_time`.

**S3. The course manifest name is hard-coded, and the manifest is read in four places.**

- **Where:**
  - `uamc_bringup/launch/practice.launch.py:461` and `uamc_bringup/launch/localize_sim.launch.py:40` read `config/course_intermediate.json` whatever `course:=` says.
  - `uamc_bringup/uamc_bringup/scorer_core.py:488` and `course_world.load_course_scene` each build `course_{name}.json` themselves.
- **Why:** the second course (a Semifinal loop, Increment 4) would need edits in all four places. That is Shotgun Surgery.
- **Fix:** have every caller use one `manifest_path(name)` or `load_course_scene`, and take `name` from `effective.scene['course']['name']`.

**S4. The scorer uses bare status codes.**

- **Where:** `scorer_core.py:384` (`STATUS_LOST = 4`) and `:450` (`message.status == 0`).
- **Why:** this is Primitive Obsession. It silently breaks if `RouteProgress.msg` renumbers its statuses.
- **Fix:** use the message's own constants (`message.LOST` and its uninitialised constant).

### Nit

- **N1. Hand-written JSON writer.**
  - **Where:** `uamc_course/src/snapshot_json.cpp:15` (`class Json`, with its own escaping and number formatting).
  - **Why:** AGENTS.md prefers maintained packages. It is small and tested, so this is a judgement call.
  - **Fix:** use `nlohmann-json3-dev` (a rosdep key) when it next changes.
- **N2. Middle Man.**
  - **Where:** `uamc_sim/src/truth_observer.cpp:139-145` (`plan_route` only forwards to `uamc_course::plan_route_reference`).
  - **Fix:** call the library directly.
- **N3. Truth-observer defaults are kept in three places.**
  - **Where:** `uamc_sim/uamc_sim/truth_config.py` `DEFAULTS`, `ObserverConfig`, and literals in `uamc_sim/src/truth_observer_node.cpp:85-91`.
  - **Fix:** keep the Python defaults, which the launch always passes, and drop the C++ literals that do not match.
- **N4. Drawn heights are copied as constants.**
  - **Where:** `truth_observer.cpp:23-25` (`kSignFaceZ`, `kLaneHalfWidth`, "as drawn by the world writer").
  - **Fix:** write these into the world index, next to the poses.

## Spec

### Must-fix

None.

### Should-fix

**S1. `map → odom` moves on every tick, not only at snaps.**

- **Where:** `uamc_localization/src/route_localizer.cpp:373-392`, together with `:178-183`.
- **What:**
  - Once lateral validity lapses, `map_from_odom()` places the car on the centreline with the path's heading.
  - So `map → odom` takes in every in-lane heading wobble on every tick (up to 0.9 rad, per the T5 log).
- **Spec:** D3 says "`d` and heading are corrected by the lane tracker… publishes `map → odom`… the existing EKF keeps `odom → base_link`." A `map → odom` that moves every tick is not the slow correction frame that REP-105 consumers expect.
- **Why it matters later:**
  - Nothing in the motion path reads it today. That is noted at `practice.launch.py:457`.
  - T10 ring occupancy and T11 bays would transform LiDAR into `map` and inherit the error.
  - The deferred snap smoothing makes this worse.
- **Fix:**
  - Hold `map → odom` constant between accepted snaps, and derive `s` from `odom` through it.
  - Or keep dead-reckoning `d` and `psi` with growing variance instead of zeroing them.
  - Do this before T10.

**S2. The matcher starts when the node is built, not at Arm.**

- **Where:** `uamc_localization/src/course_matcher_node.cpp:84-90` calls `localizer_->start()` once, in the constructor, and never resets it.
- **Spec:** D12 says "The course matcher initialises `map → odom` from it at Arm."
- **Why:** odometry before Arm is counted. A second run in the same session starts from where the last one ended.
- **Fix:** re-call `start()` when the authority's Arm or run registration arrives (an event or service the matcher subscribes to). Also add a test that runs twice.

**S3. The scorer scores driving from a perception topic.**

- **Where:** `uamc_bringup/uamc_bringup/scorer_core.py:340-371`. `landmark_crossings` reads `EVENT_CROSSED` from `/perception/landmarks`.
- **Spec:** D11 says "no result from it counts as perception evidence". T12 says to rerun "with the T7/T8 detectors".
- **Why:**
  - With `event_dropout_probability > 0`, or once T7/T8 detectors publish on `/perception/landmarks`, a detector miss or a false crossing becomes a driving verdict.
  - The scorer's truth must not share a channel with the thing being tested.
- **Fix:** compute crossings from `/sim/route_truth` (`route_s_m`) against each landmark's `s` (see S4). Or have the observer publish a truth-only crossing topic that the stack never subscribes to.

**S4. The landmark → `s` mapping has two copies, and they disagree on loops.**

- **Where:**
  - `uamc_localization/src/route_localizer.cpp:59-93` returns every pass of an edge.
  - `uamc_sim/src/truth_observer.cpp:158-168` and `:268-282` use `s_of_edge_offset`, which takes the first pass only (`uamc_course/include/uamc_course/reference.hpp:77-80`).
- **Spec:** the ownership page says "one arc-length parameterisation shared by T2 and T5". The parameterisation is shared, but this mapping derived from it is not.
- **Why:** on a loop route (Increment 4, Semifinal), the observer and the matcher would disagree about which pass a landmark is on.
- **Fix:** add `uamc_course::landmark_s(path, overlay, id) -> std::vector<double>` (every pass), and use it in both places and in the scorer (S3).

**S5. The route cursor loses `route_s_m`.**

- **Where:** `uamc_mission/include/uamc_mission/route_progress_cursor.hpp:35` (`RouteCursor{edge, s_m}`).
- **Spec:** the later-increments table says "A loop route in T1; route cursor in T4."
- **Why:** an `(edge, s on edge)` pair cannot tell two passes of the same edge apart. T9 and T11 would have to re-derive the pass.
- **Fix:** carry `route_s_m` (and the progress status) in the cursor. Make the edge pair a derived view.

**S6. Course topics are not part of the default replay gate, and `replay_smoke.py` can exit early.**

- **Where:**
  - `uamc_bringup/test/replay_smoke.py:208` breaks once clock, commands and results have arrived, without waiting for `course_recorded` topics or decision records.
  - The asserts at `:226-232` then fail intermittently.
  - `scripts/test-replay.sh` with no arguments replays a Qualification recording, so course topics and `map → odom` on `/tf` are only checked when someone passes `--record`. The workers did this by hand for T5 and O1.
- **Spec:** "adds it to the recorded topics and the replay check in the same ticket."
- **Fix:**
  - Add `and all(course_replayed[n] for n in course_recorded or {})` (and the decision records) to the break condition.
  - Have `test-sim.sh course` and `test-sim.sh localize` replay their own recording and assert the `map → odom` transform.

**S7. The scorer reads the installed manifest, not the recorded one.**

- **Where:** `scorer_core.py:480-497`. It also reads the file twice.
- **What:** re-scoring an old recording silently uses today's `uamc_sim/config` event list and bounds.
- **Why:** it breaks the archived-scorer premise that a recording scores the same later.
- **Fix:**
  - Write `scored_landmarks` and `scored_localization` into `session.json` or `course_view.json` when the run is recorded, and read them from there.
  - Fall back to the manifest only for recordings made before this change.

**S8. O1 draws the car from a second interpolation, not from `map`.**

- **Where:** `uamc_operator/src/course_model.cpp:174-195` (`pose_on_route`, linear interpolation of exported samples, using the nearer sample's yaw).
- **Spec:** O1 says "the car from sim truth and from `map` once T5 lands." The log records this as choice (2).
- **Why:** it is a third geometry copy, and it shows `s` rather than the frame that T10 and T11 will use.
- **Fix:** draw the estimate from the `map → base_link` transform. Keep `route_s_m` only as a label.

### Nit

- **N1. A truth-only assertion that T7/T8 will break.**
  - **Where:** `uamc_bringup/test/replay_smoke.py:232` asserts that every course observation is `SOURCE_TRUTH`.
  - **Why:** this breaks as soon as T7/T8 publish camera observations on the same topics.
  - **Fix:** filter by source, or assert only on truth-sourced messages.
- **N2. Overlay items carry no source or revision of their own.**
  - **Where:** `uamc_course/include/uamc_course/overlay.hpp`. Items carry only an ID; source and revision apply to the whole overlay.
  - **Spec:** D2 says "Every item has a stable ID, a source and a revision".
  - **Fix:** amend D2, or add the per-item fields.
- **N3. The planner ignores `lane_use`.**
  - **What:** zone rules are generic (`ZoneRule`) and suit bus lanes and fog. But the planner does not read `lane_use`, so a bus lane cannot be planned around yet.
  - **Fix:** note this in the Increment 4 packet.
- **N4. No overlay hook for a hand-written arc.**
  - **What:** there is no way to place a hand-written arc at a node T2 refuses. REQ-COMB-01 needs one at 199/200 and 242/262.
  - **Fix:** add it to the Increment 4 carry-forward.
- **N5. A sim-only driver ships in a car package.**
  - **Where:** `uamc_mission/src/sim_route_driver.cpp` (and `RouteDriver`) lives in `uamc_mission`, which is installed on the car.
  - **Why:** it is guarded, but driving outside the authority belongs in the sim package by structure.
  - **Fix:** move it to `uamc_sim`, and mark it for removal when T9's route task arrives.
- **N6. Stale help text.**
  - **Where:** `scripts/test-sim.sh:16-17` still says the course smoke is "Not scored".
  - **Why:** it has been scored since T6c.

## Fit for T7–T12 and Increments 4–5

**Good as is:**

- the `@evaluator` registry and `Ledger` (`scorer_core.py:312`)
- `course_view.json` as the operator's and the replay's single view
- the generic overlay `ZoneRule` (bus lane, fog)
- closures
- `plan_route_reference` as the one route source
- `RouteProgress` as the shared estimate and truth type

**Will need rework if left:**

- Spec S1 (`map → odom`) and S2 (start at Arm), before T10 and T11
- Spec S3 and S7 (scorer truth source and recorded events), before T12
- Spec S4 and S5 (pass-aware landmark `s` and cursor), before the Semifinal loop
- Standards S1 (geometry in `uamc_course`), before T10's ring occupancy

## Fixes applied

Fixed on `increment-3` in the `R2:` commits after `9cf7a81`. Details and checks are in the
"Review half 2 fixes" entry of the [decisions log](../../wiki/2026-12-10-increment-03-decisions.md).

| Finding | Result |
| --- | --- |
| Standards S1 (geometry in the course library) | Fixed. `uamc_course` computes landmark poses, junctions and ring circles once and exports them; the writer, truth observer, matcher and operator read them. |
| Standards S2 (one sim guard) | Fixed. New package `uamc_sim_guard` (C++ and Python); the truth observer, `sim_route_driver` and the light scheduler use it. |
| Standards S3 (manifest path) | Fixed. `course_world.manifest_path` / `load_manifest` are the one reader; `localize_sim.launch.py` has a `course` argument. |
| Standards S4 (message constants) | Fixed. The scorer uses `RouteProgress.LOST` and `UNINITIALISED`. |
| Spec S1 (`map` to `odom` every tick) | Fixed. Held between snaps, stepping at an accepted snap; test added. D3 smoothing is still not done (open item, unchanged). |
| Spec S2 (start at Arm) | Fixed. The matcher starts a run on a new armed `arm_id` from `/authority/status`; a second run is tested. `start_on_arm:=false` for the authority-less sim check. |
| Spec S3 (scorer truth source) | Fixed. Crossings come from `/sim/route_truth` against the route positions in the recorded snapshot; `/perception/landmarks` is not read. |
| Spec S4 and S5 (every pass, cursor) | Fixed. `s_of_edge_offset` returns every pass, `nearest_pass` picks one, and both the localizer and the observer use them; `RouteCursor` carries `route_s_m` and the status. A loop-route test drives two laps. |
| Spec S6 (replay race, course case) | Fixed. `replay_smoke.py` waits for every recorded topic and the decision records, or its timeout. `test-replay.sh --course` generates and replays a course recording. |
| Spec S7 (recorded manifest) | Fixed. `course_view.json` embeds `scene_manifest`; the scorer reads it and falls back to the installed one with a warning for old recordings. |
| Spec S8 (O1 map pose) | Fixed. The operator draws the pose from the `map` to `base_link` transform (tf2); no pose without the transform. |

Nits:

| Nit | Result |
| --- | --- |
| Standards N1 (hand-written JSON writer) | Skipped. Small and tested; change it with the next schema change (needs a rosdep key and a package dependency). |
| Standards N2 (middle man) | Fixed. The node calls `plan_route_reference`. |
| Standards N3 (observer defaults in three places) | Skipped. The C++ literals are the library defaults the unit tests rely on; a mismatch is not present today. |
| Standards N4 (drawn heights copied) | Skipped. Needs the world index to carry heights; do it when T7 needs the camera heights. |
| Standards N5 (sim driver in a car package) | Skipped. Moving it needs `practice_driving` and `ReferenceAdapter` exported from `uamc_mission`; it is guarded now and goes at T9. |
| Standards N6 (stale help text) | Fixed. |
| Spec N1 (truth-only assertion) | Skipped. The replay check still asserts truth only on the topics the truth observer publishes; nothing else publishes them yet. Revisit at T7. |
| Spec N2 to N4 | Skipped. Increment 4 carry-forward notes, not code. |

Flaky timing tests (separate commit): see the decisions log. `PacedRun.QEndsTheRunCleanlyAtAPause`
failed under full CPU load because its 20 s wait for a prompt is wall-clock; the bound is now 60 s.
The other two did not fail in repeated runs under load here and are documented, not changed.
