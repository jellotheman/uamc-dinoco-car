# Increment 3 stage C, part 2: the last T12 items and the stage close

Written 2026-12-13, mid-T12. Everything below was true then. Check the current
state (branch, `git status`, the state file) before acting on any of it.

Earlier handoffs in this series: [stage C start](2026-12-12-increment-03-stage-c.md)
and [part 1](2026-12-12-increment-03-stage-c-part-01.md). The user's standing
rules are in the [stage B remaining](2026-12-12-increment-03-stage-b-remaining.md)
handoff, under "Working preferences". This page lists only what changed since
then. Everything here is simulation or unit-test evidence; none of it is
physical evidence.

## Initialise the next session

1. **Workspace.** WSL Ubuntu-24.04, worktree
   `/home/sreer/.codex/worktrees/inc3-stage-c/uamc-increment-3`, branch
   `inc3-stage-c`, ROS_DOMAIN_ID 50 (97 is replay-only). Run
   `git rev-parse --show-toplevel` and `git status --short --branch`. The base
   `increment-3` is at `2b84e66` and had not moved. Nothing is pushed.
2. **Read, in order:**
   - `AGENTS.md`, `README.md`, `docs/README.md`, `ros2_ws/src/README.md` and
     `docs/guides/testing.md` ("Running checks");
   - the "Context ingestion" and "Working preferences" sections of the
     [stage B remaining](2026-12-12-increment-03-stage-b-remaining.md)
     handoff;
   - the [stage C start](2026-12-12-increment-03-stage-c.md) handoff, its
     section "What stage C builds on";
   - the T12 row of the
     [Increment 3 plan](../plans/2026-12-10-increment-03-intermediate-heat.md)
     and the end of the
     [decisions log](../../wiki/2026-12-10-increment-03-decisions.md);
   - the design requirements REQ-BASIC-01..05, REQ-ROUTE-02 and
     REQ-ROUTE-05 in `docs/design/system-requirements.md` and
     `verification-validation.md`;
   - the [task architecture review](../reviews/2026-12-13-increment-03-task-architecture.md);
   - `docs/wiki/2026-12-13-verified-detector-training.md`, if it is committed
     by then. The user's background session wrote it, and it records that a
     verified T8 hold-out met its targets. If so, the T12 real-detector run
     (`detector:=true observation:=true`) may no longer be blocked. Check that
     page before treating the run as open;
   - this page.
3. **Read the local files** (outside the repo):
   - `/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-stage-c-state.md`, the per-ticket log;
   - `.../increment-03-seams.md`, the one-owner-per-idea table and its "Stage C additions";
   - `.../increment-03-common-brief.md`, the brief every worker reads.
4. **Read the memory notes** at
   `/home/sreer/.claude/projects/-home-sreer-projects-uamc/memory/`. Several
   rules come from them:
   - Workers, fixers and docs passes use Sonnet.
   - The next code review is **Sonnet**, on the user's explicit instruction.
   - Scope control never means dropping a feature the design requires. Decide
     from `docs/design/` yourself instead of asking the user.
5. **Confirm nothing is running:**
   `pgrep -af 'gz sim|test-sim|colcon|until grep'`. If anything is, run
   `ROS_DOMAIN_ID=50 ros2 daemon stop`.
6. **Session rules that matter most:**
   - The session coordinates. Run one fresh worker per ticket. Never put a
     coordinator inside a worker.
   - Run long checks as `./scripts/run-logged.sh LOG ...` with
     `--incremental`, and reuse the one install.
   - Run one Gazebo at a time, and no sim while a build runs.
   - Write no polling loops. `run-logged` prints "done: exit" only to the
     console, so `until grep` watchers never end.
   - When a check fails, run that one case alone once to learn whether it is
     load. Then report both results to the user with reasoning, and don't rerun
     the whole mode.
   - Qualification and Basic behaviour stay unchanged, and there is no speed
     increase.
   - Commit locally with a Co-Authored-By trailer. Never push without asking.
   - Explain jargon plainly, say what is sim-only, and end each report with a
     plain list of every check run and its result.
7. **Shared worktree.** The user runs a background session in this same
   worktree. It edits docs: the README files, `docs/`, the plan, the decisions
   log, the architecture review, `uamc_sim/training/README.md` and two
   untracked pages. **Never stage, commit or revert those files.** Commit with
   explicit paths only. Coordinate with the user before the docs pass touches
   any of them.

## Where stage C stands

T9, T10 and T11 are done in sim, reviewed and documented. The earlier T12
pass (`23ddfa5`..`d761601`) passed the clean gate at `ce33c21`: 2,228 tests,
0 failures. The user then required the three items that pass left open: a
stop sign, a static obstruction, and a red-light stop that leaves the car on
the crosswalk. The user also required that the bus lane is never driven on.
Commits since `19249d8` (the architecture report):

| Commit | What | Checked |
| --- | --- | --- |
| `9aa8a01` | Never hold with the car on a crosswalk. A route line's stop point moves short of any crosswalk; scorers judge the hold there. | With `10e604e` below |
| `6604499` | Stop lines mean stop: `kind: stop` lines with a `zone`; `YieldHandler` `full_stop` (full stop, then go on a fresh clear view). | test-ros 2,245 / 0; Basic 5 of 6, `stale` passed alone |
| `10e604e` | Sim lamp range 2.0 to 2.3 m, so the car sees the light from its new hold short of the crosswalk. S2 never measured a failure at 2.0 m. Reading a lamp at about 2.2 m is a car check (C3). | test-ros 2,245 / 0; signal 7/7; intermediate 3/3; roundabout 5/5 |
| `e2c6871` | Stop lines on the route, mirrored for keep-left (D10), like the crosswalk bars: `sl_junction_north` and `sl_bottom_road` with conflict zones; scorer event `route_stop_line` in the shared `route_events.py`. | Not passing yet (see below) |
| `a3bbe75` | Bus lane: the real red lane from `uamc_sim/assets/organiser/Track.svg` (`#ff0000`, x 6.807–15.085, y 3.451–3.799) replaces the example zone. The planner blocks every edge of a `bus_only` zone (only the dead-end movement 1068 touches it). Basic holds instead of bypassing on a course that declares a bus lane. `test_track_paint.py` checks the polygon. | test-ros 2,270 / 0 (one serial retry) |
| `6ae8d78`, `b6843de` | Static obstruction on route tasks: `RouteBypassHandler` and `RouteObstruction` reuse Basic's `BypassReference`. An obstacle post sits on the bottom road. The bypass is tracked against the departure lane line in the **odometry** frame, because the route matcher assumes the car is on the route and cannot see its sideways offset. The junction zones are resized so the camera can see them whole from the stop line. | Intermediate nominal fails scoring (below) |

### Uncommitted work in progress (not built or tested)

The worker paused mid-fix with edits in `uamc_bringup` (`route_events.py`,
`test_route_events.py`, `score_intermediate`) and `uamc_mission`
(`route_bypass`, `route_obstruction`, `test_route_bypass.cpp`). A copy is at
`/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/T12-obstruction/wip-uncommitted.patch`.
It contains:

- the bus-lane scorer judging against the painted polygon only (the extra
  0.35 m strip along edge 1068 is dropped);
- `standstill_runs` measuring a 0.5 s stop in full, with the 0.45 s dwell
  unchanged;
- route times taken in route order, for a route that passes a place twice
  (probably the `cw_east_road` diagnosis);
- the bypass measured against the stretch's chord instead of the reference's
  own tangent, which wobbles by about 0.02 rad, about 5 cm over 2.5 m;
- after the return arc, tracking the departure line until settled, then
  holding as a failed return if the stretch ends first.

Read the diff before keeping it. Build it and test it before any sim.

### Last Intermediate result: nominal, fourth run, before the WIP

The car drove the whole route and parked. The scorer failed six items.
Evidence:
`increment-03-evidence/T12-obstruction/intermediate/intermediate/nominal/score.json`
and `sim-intermediate-4-nominal.log`.

1. **`never_on_bus_lane`:** a scorer geometry bug. The strip along edge 1068
   overlaps the route's own junction path. The WIP fixes it.
2. **`stood_still_before_line`, at both new lines:** the scorer lost its
   0.1 s look-ahead and measured a 0.5 s stop as shorter than the 0.45 s
   dwell. The WIP fixes it.
3. **`returned_to_route`:** the car returned 0.138 m off against a 0.05 m
   tolerance. Earlier it was 0.44 m, before the odometry-frame fix. The WIP's
   chord and settle changes target it.
4. **`bay_s2` `no_contact_with_parked_cars`:** 0.025 m clearance, probably a
   knock-on of item 3.
5. **`cw_east_road` `no_standstill_before_entry`:** not yet diagnosed. The
   WIP's route-order times may be the cause.

The three runs before it failed:
- runs 1 and 2: the junction zone was partly outside the camera view, so the
  car waited forever at `sl_junction_north`;
- run 3: no return to the route after the bypass, then "Cannot plan the bay
  maneuver".

### Decisions already made (don't reopen without new evidence)

- **Stop lines:** the organiser's bars at junctions without a light are
  painted for keep-right traffic. They are mirrored onto the keep-left
  route's own approach, at the same distance from the junction, as the
  crosswalk bars are (D10).
- **Crosswalks:** no hold leaves the car on a crosswalk (REQ-BASIC-02). The
  signal holds short of `cw_junction_south`.
- **Bus lane: never driven on, without exception.**
  - The planner refuses bus-only edges, and a task whose only route needs one
    is refused at setup.
  - Any bypass holds instead of entering the bus lane.
  - Every course run fails if any part of the car's footprint enters it.
- **Obstruction placement:** the bottom-road stretch, declared in the overlay
  as the permitted bypass stretch, with the scan checking it clear. That road
  has only one 0.36 m lane with bays on both sides, so there is no real
  oncoming lane. The two-lane arms are about 1.95 m of straight, too short
  for the 2.55 m bypass. Accepted as a sim assumption; open item for the car.
- **No speed increase**, and no faster-than-real-time sim: the authority's
  timeouts use the wall clock. Use `--cases nominal` while iterating. One
  Intermediate case takes about 4–4½ minutes.

## Next actions

1. **Finish T12 obstruction and bus lane.** Use one fresh Sonnet worker,
   briefed from this page. It starts from the WIP (keep or drop it after
   reading). It builds and runs the unit tests, then `intermediate
   --cases nominal`, at most twice. If nominal still fails, report to the user
   with the causes.

   When nominal passes, run each once:
   - full `test-ros.sh --incremental`;
   - `test-sim.sh` modes `intermediate` (3 cases), `signal`, `roundabout`,
     `parking` and `basic`;
   - `test-scorer-compat.sh --archive-root
     /home/sreer/.local/state/uamc/rewrite-delivery/increment-02-evidence
     --baseline
     /home/sreer/.local/state/uamc/rewrite-delivery/increment-03-evidence/stage-b-close/scorer-baseline/baseline.json`.
     The scorers changed, so it is required.

   Evidence goes in `increment-03-evidence/T12-obstruction/`.
2. **Sonnet code review** of `9aa8a01..HEAD`, with Sonnet fixers if needed.
   The review checks especially:
   - that the resized junction zones still cover the paths that crossing
     traffic takes;
   - the odometry-frame bypass handover back to route tracking;
   - the shared `approach_speed` and `has_bus_lane` changes in Basic's path,
     which must leave Basic's behaviour unchanged.
3. **Docs pass**, Sonnet. Coordinate with the user's background docs session
   first. It updates:
   - the decisions log and the plan's T12 row;
   - the package READMEs and the testing guide;
   - the seams "Stage C additions";
   - the state file.

   Open items to record:
   - the real camera reading a lamp at about 2.2 m (C3);
   - no real oncoming lane at the bypass;
   - the real-detector run;
   - the replay script's 75 s limit;
   - own-lane crosswalk zones;
   - no parking correction move exercised;
   - forward bay entry;
   - the rear re-check of the bay;
   - the organiser's bus-lane and fog rules.
4. **Stage C close.** Run clean `./scripts/test-ros.sh`; it prints
   "Verification output: DIR". Then, on that install
   (`--install-base DIR/install`):
   - every sim mode: `all`, `signal`, `roundabout`, `parking`, `intermediate`,
     `course` and `localize --odom-error car_like`;
   - `test-replay.sh` and `test-replay.sh --course`;
   - `test-scorer-compat.sh`.

   Evidence goes in `increment-03-evidence/stage-c-close/`. Then merge
   `inc3-stage-c` into `increment-3` locally, and **ask before any push**.

## Known flakes (record, don't retry)

- **Unit tests:**
  - `ekf_synthetic_test` under load;
  - `test_terminal_continuity` and `mission_authority_contract_test` in the
    parallel pass (they pass on the serial retry);
  - `mission_nav2_host_test` wrote no result once.
- **Sims:**
  - Basic `stale` or `prohibited`: receipt timing in the scorer;
  - the authority join blip (documented in `9b13204`).
