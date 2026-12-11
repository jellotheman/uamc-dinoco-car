# Increment 3, stages S and A

Written 2026-12-11 on branch `increment-3`, in the worktree
`/home/sreer/projects/uamc-increment-3`, at the commit that adds this note.
Every claim was true then; check the branch before acting. The earlier
handoffs are the [A6-sim close](2026-12-10-a6-sim-close.md) (the baseline this
branch forked from, through A6-phys) and the newest A6 notes,
[A6-phys Phase A](2026-12-10-a6-phys-phase-a.md) and
[Phase B, part 1](2026-12-10-a6-phys-phase-b-part-01.md). The record of every
step is the [Increment 3 decisions page](../../wiki/2026-12-10-increment-03-decisions.md#implementation-log);
the plan is the [Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md).

**Increment 3 is partial.** Stages S and A are done in simulation and replay
(S3 waits for a powered Pi). Stages B (T7, T8), C (T9–T12) and D (C1–C5) have
not started. Nothing here is physical evidence.

## 1. Checkpoint

- **Branch `increment-3`, HEAD `f22c8a0`** before this note and the
  documentation pass that follows it. Forked from `A6-phys` at `96c4f69`; the
  baseline of this run is `b70d1f3`. **Not pushed.** Ask before pushing.
- Working tree clean at `f22c8a0`.
- Gate on `f22c8a0`: see [section 3](#3-final-gate-on-f22c8a0).
- The user's go-ahead on 2026-12-10 covers stages S and A only. Stages B–D
  need a new go-ahead.

## 2. What landed

One commit per ticket, newest review and fix commits listed after their
ticket. Details, findings and checks per ticket are in the decisions page's
implementation log.

| Ticket | What | Commit |
| --- | --- | --- |
| S1 | Nav2 Route Server spike. Decision: our own Dijkstra behind a `RouteProvider`; the Route Server works as a fallback. T1 validates uint16-range IDs and duplicate edge IDs. | `dee1962` (log) |
| S2 | Headless sign and light render spike. A lamp changes colour headless through `visual_config` by entity id; a sign texture renders; a 640 x 480 sign is 15 px at 1.5 m. | `2f70ae1` (frames; its log entry rode in `a415a3a`) |
| T3a | Interface set: 17 messages (task state, route progress, landmark event, typed observations, decision record). | `98cb3f9` |
| T1 | `uamc_course`: ROS-free course model (GraphML, overlay, traffic side, routes, snapshot). | `a415a3a` |
| T3b | `uamc_task` and task-neutral authority and stopping; `/mission/task_state` replaces `/mission/basic_state`. | `605eed7` |
| T4 | Behaviour layer: rule handlers, arbiter, per-tick decision record, one task registry. Qualification and Basic ported unchanged. | `43f5ced` |
| Review half 1 | T3b and T4: 1 must, 14 should, 10 nits. | `9858c06` |
| R1 | Half 1 fixes (progress across epochs, handler ownership, one publisher, yaw helper consolidation). | `d4f7f93`, docs `73c6475` |
| T2 | Reference builder: fillet-smoothed route path, the one `ArcLengthPath` arc-length type, adapter output `adapt_course`. | `42a7c93` |
| T6a | Course-driven sim world, Intermediate scene, light scheduler, `test-sim.sh course`. | `d901be7` |
| T6b | Sim truth observer, connected 77-edge route (about 31 m), `course:=intermediate` in `practice.launch.py`. | `c35f454` |
| T6c | Shared scorer core with per-event verdicts and `score_course`. | `58d1e1c` |
| T5 | `uamc_localization`: `RouteLocalizer` and `course_matcher` (route progress, `map` to `odom`, snaps), `test-sim.sh localize`. | `7d8256d` |
| O1 | Operator view for course sessions (course panel, task, decision, progress, signals, landmarks). | `d81fcbb` |
| Review half 2 | T1, T2, T5, T6, O1: 0 must, 12 should, 10 nits. | `9cf7a81` |
| R2 | Half 2 fixes: one owner for landmark geometry, every-pass route position, new `uamc_sim_guard`, matcher holds `map` to `odom` between snaps and starts at Arm, scorer reads truth plus the recorded manifest, replay waits for every topic, wall-clock bound widened. | `2ebd073`, `3b063e4`, `e38cbf9`, `f22c8a0` |

The plan adds a Done column and the decisions page a status table; the
documentation pass that follows this note ticks them.

## 3. Final gate on `f22c8a0`

Clean gate and one install reused for every other mode. Evidence is in
`increment-03-evidence/final-gate/summary.md` in the local delivery directory
(not in the repository).

| Step | Command | Result | Counts |
| --- | --- | --- | --- |
| 1 | `MAKEFLAGS=-j2 ./scripts/test-ros.sh` (clean) | pass, 14m30s | 1806 tests, 0 failures, 2 skipped |
| 2a | `./scripts/test-sim.sh all --install-base <that install>` | pass, 4m39s | 10 of 10 cases |
| 2b | `test-sim.sh course --install-base ...` | pass, 55 s | 6 of 6 landmark events |
| 2c | `test-sim.sh localize --odom-error car_like --install-base ...` | pass, 4m07s | 10 snaps accepted, 0 rejected; after-snap max 0.093 m; between snaps max 0.154 m; wrong start rejected, status LOST |
| 3a | `test-replay.sh --install-base ...` | pass, 52 s | isolated replay, live isolation |
| 3b | `test-replay.sh --course --install-base ...` | pass, 14 s | course topics, route truth, route progress, decision records replayed |
| 4 | `test-scorer-compat.sh` (archive increment-02, baseline T3b) | pass, 18 s | 13 of 13 matched |

No leftover gz, ros2 or ruby processes. Domain 97 was used only by replay.

## 4. Sim only, or needs the car

Everything above is simulation and replay. Specifically:

- **Sim only by construction:** the truth observer (D11), the light scheduler,
  `sim_route_driver`, `/sim/signal_truth`, `/sim/route_truth`, the course scene.
  `uamc_sim_guard` makes each refuse to start outside a Simulation session.
- **Sim proves, car still needed:** the behaviour layer, authority and the task
  registry carry over with little change (replay of car recordings will check
  them). The matcher's bounds (0.15 m after a snap, 0.30 m between) are
  provisional until the car loop C4. Landmark density and the real miss rate
  are C4 questions. Odometry drift on the car is only as good as the A4 fit
  behind `odom_error:=car_like`.
- **Not touched, still needs the car:** detection (T7, T8 and C3, C5), parking
  and reverse (C1, C2), and any physical driving. The course run in the sim
  currently uses the **Qualification** task on the Intermediate scene; the real
  Intermediate task arrives with T12.

## 5. Open items

- **S3 (detector speed on the Pi 5)** waits for a powered Pi (Q4).
- **D3 smoothing is done** (the `D3:` commit after `1be6dc7`). `map` to `odom` is held
  between snaps and, at an accepted snap, blends to its new value over
  `correction_blend_m` (0.4 m) of odometry travel; `RouteProgress` takes the
  correction at once. Sim-checked only; the 0.4 m is not measured on the car.
- **Lateral `d` and heading `psi` on the car.** With no lane measurement the
  matcher knows only travelled distance. It needs the lane tracker's offset on
  the car (C4). In the sim a pure-pursuit driver swung 0.6 m off the route in
  the junction corner and read 1 m too far; Nav2 RPP held the route.
- **T2 refused movements.** 14 keep-right and 13 keep-left movements are below
  the 0.411 m minimum radius at nodes 186, 187, 199, 200, 206–208, 210, 242,
  245, 262, 270, 402 and 482. The roundabout (333–341) and the junction near
  57–60 build. A route through those nodes needs a hand-written arc or more
  nodes. The connected sim route avoids them.
- **Two wall-clock timing tests** still pump on wall-clock windows:
  `mission_nav2_host_test` (`DoesNotHoldOnAStaleLane`, 180 and 230 ms against a
  310 ms limit) and `test_sustained_basic_bypass_past_freshness_window` (20 ms
  wall steps). Each failed once under load and passes alone. The paced sweep
  test's wait was widened to 60 s in `f22c8a0`. If one fails at a stage gate,
  rerun it alone before treating it as a regression.
- **Skipped review nits** (reasons in the two reviews' "Fixes applied"): half 1
  S14 (source order); half 2 Standards N1 (hand-written JSON writer), N3
  (observer defaults in three places), N4 (drawn heights), N5 (sim driver in a
  car package; moves at T9), Spec N1 (truth-only replay assertion; revisit at
  T7), Spec N2–N4 (Increment 4 notes).
- **Organiser inputs still due:** the red bus lane and fog zone rules.
  When they arrive add them as overlay rules in T1 and, if behaviour changes,
  as a constraint handler.
- **Practice assumptions** (see the plan's "Open organiser inputs"): parking
  tolerance, start pose, neighbouring bays occupied, Wi-Fi light feed format,
  keep-left layout, course revision and route assignment.
- **Stages B–D not started.**

## 6. The ownership rule and seams for stage B and C workers

Read [the seams page](#the-seams-page) first. The rule: each idea has
one owner; later tickets extend the owner and never add a second copy.

| Idea | Owner | What later tickets do |
| --- | --- | --- |
| Messages (task state, route progress, landmark event, observations, decision record) | T3a, `uamc_interfaces` | Change the message in one commit. T7 and T8 publish `LandmarkEvent` and the typed observations with `source` camera; no new near-duplicates. |
| Task definition (required inputs, reference sources, finish rule, reverse flag, start pose, handler list) | `uamc_task`, one type and one registry | T9–T11 add handlers and definitions here. T11 sets the reverse flag. |
| Course snapshot, route planning, landmark geometry, junction and ring circles | `uamc_course` (only it parses GraphML and YAML) | Everyone takes the typed snapshot. A new overlay field is a T1 change. |
| One arc-length parameterisation `s` and every-pass lookup | `ArcLengthPath` (`uamc_course`) | T9–T11 and T5 use `s_of_edge_offset` and `nearest_pass`. |
| Route cursor | matcher estimates (`uamc_localization`), T4 consumes via `route_cursor_from_progress` | Handlers do not estimate position. |
| Yaw and angle helpers | `uamc_assessment/angle.hpp` | Do not add another. |
| Sim-only guard | `uamc_sim_guard` | Every new sim-only node calls it first. |
| Observation sources | truth observer now | T7 and T8 publish the same topics (`/perception/signs`, `signals`, `bays`, `zones`, `landmarks`); consumers never branch on `source`. |
| Scoring | `uamc_bringup.scorer_core` | New events are evaluators, not forks of `score_basic` or `score_practice`. |
| Decision record | T4, one per tick | Handlers narrate through their proposal. |
| Generic operator view | O1 | T9–T12 add signal, roundabout and parking views; the task, decision and progress panels exist. |

### The seams page

The ownership page, `increment-03-seams.md`, lives in the coordinator's local
delivery directory and is not in the repository. The table above is its
content as of the end of stage A, and the plan's
[Order section](../plans/2026-12-10-increment-03-intermediate-heat.md#order)
states the same rule.

## 7. Next action

Wait for the user's go-ahead for stage B (T7 white stop lines and crosswalks,
T8 detector and observation nodes), then stage C (T9 signalized junction, T10
roundabout, T11 reverse and parking, T12 end to end). T7 and T8 may run in
parallel; both depend only on T3a and T6, which are done. Start each worker
with the read-first list in the plan's "Context ingestion", the common brief
and the seams table above, on the same branch, with one code writer at a time.
Machine limits stay: `MAKEFLAGS=-j2`, `--executor sequential`, one Gazebo at a
time, domain 97 only for replay.

Stage D (C1–C5) needs the car and A6-phys Phase B; it is independent of the
stage B and C order.
