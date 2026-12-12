# Increment 3, stage C: start here

Written 2026-12-12 13:20 UTC. Everything below was true then. Check the
current state (branches, worktrees, the plan's Done column, the state file)
before acting on any of it.

This handoff starts stage C (T9–T12) in a new harness. The companion
[stage B remaining](2026-12-12-increment-03-stage-b-remaining.md) handoff
holds the stage B leftovers, the full context-ingestion list, the checkpoint,
and the user's **working preferences**. Read that page's "Context ingestion"
and "Working preferences" sections first; they apply here unchanged.

## Stage C in one paragraph

Stage C is the Intermediate capabilities, all provable in sim against the
truth observer, which stands in for camera perception until T12:
- **T9:** signalized junction.
- **T10:** roundabout.
- **T11:** reverse and parking.
- **T12:** one end-to-end Intermediate run, with the truth observer and then
  with the T7/T8 detectors.

The tickets, dependencies and done-checks are in the
[plan's stage C table](../plans/2026-12-10-increment-03-intermediate-heat.md#stage-c-intermediate-capabilities-sim-provable),
and the decisions (D4, D7, D9 and others) are on the
[decisions page](../../wiki/2026-12-10-increment-03-decisions.md). Also read the
plan's "What stage A taught, for the stages that follow" and "What this sets up
for Increments 4 and 5" before designing.

## Parallel with this handoff

- **T9, T10 and T11 can run now, in parallel with stage B's remaining
  tasks.** They need only stage A plus what stage B already merged, not the
  trained detector.
- **T12 waits** for T9–T11 and for stage B's training run (its detector half).
- **How to run in parallel:**
  - Give each worker its own worktree off `increment-3` and its own ROS domain.
    There is no shared lock.
  - Don't run a sim while another worker builds: sims time themselves by the
    wall clock.
  - Merge into `increment-3` locally, and ask before any push.

## What stage C builds on (owners; extend them, don't copy them)

The one-owner-per-idea table is
`/home/sreer/.local/state/uamc/rewrite-delivery/increment-03-seams.md`.

### Course and routing (`uamc_course`)

- The GraphML plus overlay loader, and `CourseSnapshot`, the single owner of
  course facts. The snapshot now also checks `overlay.item_order`, and
  `overlay.rule_conflict` is a build error.
- `course_route.hpp`, the one route setup. It needs `route_min_radius_m`, from
  `config/reference.yaml`.
- Qualification and Basic are now small overlay courses too (T8f-d).
- The Intermediate overlay ("r2") was re-placed on the organiser's
  `Track.svg` drawing (T8g). Its stop-kind lines are signal and yield lines.
  The roundabout signs are `sign_roundabout_*`.

### Mission (`uamc_mission`)

- `task_runner.hpp` is the one tick loop.
- `rule_handler.hpp` and `arbiter.hpp` are the handler interface and the
  arbiter.
- `stop_target.hpp` (`decide_stop_target`) is the single place that decides
  where to stop: a camera line within 0.30 m, else the overlay line with a
  0.15 m margin while localised.
- `StopLineHandler` (kind `stop_line`): signs act as a cross-check that holds
  the car. There is one stop rule per approach.
- `HandlerInput::along_track_m`.
- **T9 to T11 add handlers here.**

### Observations and zones

- `ZoneObservation` on `/perception/zones` is the one conflict-area message,
  with zones named by overlay ID. T10's ring zone and T11's bay occupancy
  should use it.
- `uamc_assessment::Coverage` is the one coverage owner.

### Localization (`uamc_localization`)

- The route matcher ignores landmark sightings taken round a bend
  (`max_sighting_turn_rad`).
- It passes `test-sim.sh localize --odom-error car_like`, with about 0.07 m
  of error just after a correction.

### Sim (`uamc_sim`)

- `course_world.py` writes every world: Intermediate, Qualification and
  Basic. Its manifest props (obstacles, crossing occupant) are where T11's
  parked cars and objects go.
- The truth observer and the light scheduler run for course sessions only.
  `test-sim.sh course` is the Intermediate smoke.
- The Intermediate floor is drawn as about 35 texture blocks of 4.096 m. More
  separate textures slowed the world to a quarter of real time; keep that in
  mind when adding props.

### Scoring

- `scorer_core` evaluators are keyed by overlay ID. Basic and Qualification
  are now evaluators (`basic_events.py`, `practice_events.py`). Add
  Intermediate events the same way.
- `score_course` scores per landmark.

### Wall-clock timing

- Authority's sensor timeouts use the wall clock, so the sim must stay near
  real time.
- Sims render on the GPU by default (`UAMC_SIM_RENDER`).

## How to check work

Follow the testing guide's "Running checks (people and agents)":
- **Wrap long runs** in `./scripts/run-logged.sh LOG cmd`.
- **Build once:** `./scripts/test-ros.sh --incremental`. A full unit-test run
  takes about 2.5 min now.
- **Then pass that install to the sim gates:** `test-sim.sh … --incremental`.

Each ticket's done-check names its sim cases. New `test-sim.sh` modes or cases
for T9–T11 (and the `intermediate` mode for T12) are part of the tickets.
Qualification and Basic must still pass (`test-sim.sh all`) and the archived
scorer comparison must still match 13/13.

Known flakes, which you should record rather than retry:
- `ekf_synthetic_test` under parallel load (it passes alone);
- Basic "stale" fault attribution (stage B remaining, task 1);
- the Nav2 costmap and Gazebo crash at shutdown (task 2);
- "Lane observation stale" when a build runs beside a sim.

## Open organiser inputs and risks

See the plan's "Open organiser inputs" and "Risk: what sim can prove and what
only the car can".
- The parking tolerances, and whether the organiser publishes a Wi-Fi signal
  feed (T9 keeps the signal source behind the observation type), are still
  open.
- Stage D (car checks) waits for A6-phys Phase B. Nothing in stage C is
  physical evidence.

## Suggested skills

Skills are in `/home/sreer/projects/uamc-v2/.agents/skills/`; read each
`SKILL.md`.
- **`chief-of-staff`:** coordinating one worker per ticket.
- **`uamc-deliver-rewrite-increments`:** the project's increment delivery
  process.
- **`codebase-design`:** handler and seam placement.
- **`tdd`:** handlers, test-first, with injected time.
- **`diagnosing-bugs`:** failures.
- **`code-review`:** the stage C review before T12 closes.
- **`handoff`:** the closing handoff, saved in `docs/development/handoffs/`.
