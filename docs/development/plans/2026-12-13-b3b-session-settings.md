# B3b session settings plan

2026-12-13. Task plan for step **B3b** (group G2, second half) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
based on `increment-3` at `c7a64bd`. Branch `b3b-session-settings`, worktree
`/home/sreer/projects/uamc-b3b`. Source: review
[D-10](../reviews/2026-12-13-increment-03-task-architecture.md) ("export the
release window once") and
[analysis D-10 and group A](../reviews/2026-12-13-architecture-review-analysis.md).
B3a (shared scorer geometry, the 0.06 m return tolerance, lane departures)
and B4 (mission moves) are merged. Sim only: nothing here is car evidence.
Gazebo is not run here. The coordinator runs the one sim case named under
[After merge](#after-merge-coordinator).

## Problem

The scorers re-state mission numbers as their own constants, each with a
comment such as "the mission's ...". If one side changes, the other does not,
and the scorer then judges the car against a rule the car never ran.

Duplicated numbers found by grepping the mission constants against the
scorer constants at `c7a64bd`:

| # | Number | Mission | Scorer | Value |
| --- | --- | --- | --- | --- |
| 1 | Crosswalk release window | `include/uamc_mission/crosswalk_route.hpp:19` `kCrosswalkReleaseWindowM`, used at `src/practice_mission.cpp:691` | `scripts/score_intermediate:21` `CROSSWALK_RELEASE_WINDOW_M` (into `release_window_s`, `:64-65`) | 1.5 m |
| 2 | Route bypass hold distance | `include/uamc_mission/route_bypass.hpp:64` `RouteBypassConfig::hold_distance_m`, parameter `route_bypass_hold_distance_m` (`practice_mission.cpp:442`) | `score_intermediate:25` `OBSTRUCTION_HOLD_DISTANCE_M` | 0.5 m |
| 3 | Route bypass offset | `include/uamc_mission/bypass.hpp:32` `BypassGeometry::offset_m`, parameter `route_bypass_offset_m` (`:436`) | `score_intermediate:26` `MIN_BYPASS_OFFSET_M` (half the offset must be seen) | 0.10 m (scorer 0.05 m) |
| 4 | Route bypass length | `bypass.hpp:33` `BypassGeometry::length_m`, parameter `route_bypass_length_m` (`:437`) | `score_intermediate:27` `RETURN_BY_M` = 2.55 − 0.80 (obstacle ahead of the departure) + 0.20 margin | 2.55 m (scorer 1.95 m) |
| 5 | Bypass return tolerance (Q-6) | `src/route_obstruction.hpp:41` `Config::aligned_lateral_m` (no parameter) | `score_intermediate:30` `RETURN_TOLERANCE_M` | 0.06 m |
| 6 | Route margin of a route-only stop target | `include/uamc_mission/stop_target.hpp:89` `StopTargetLimits::route_margin_m` (no parameter; local in `signal_handler.cpp:10`, `yield_handler.cpp:16`, `practice_mission.cpp:375`) | `uamc_bringup/signal_events.py:9` `ROUTE_MARGIN_M`, used in `HOLD_CLEARANCE_LIMIT_M` (`:12`) and `crosswalk_events.hold_reach` (`:50`) | 0.15 m |
| 7 | Stop distance (front + stop target) | `practice_mission.cpp:671` `footprint_front_m_ + drive_limits_.stop_target_m` | `signal_events.py:12` literal `0.52` in `HOLD_CLEARANCE_LIMIT_M` (used by `signal_events.py:61` and `route_events.py:230`) | 0.52 m |

Number 7 needs no new record: `profile.footprint_front` and
`limits.stop_target_m` are already in every `session.json`; the scorer only
has to read them instead of the literal.

Checked and **not** duplicated (no change):

- Bypass shape `route_bypass_shift_out_end_m` 0.83 and
  `route_bypass_return_start_m` 1.52: mission only. They are recorded with the
  other bypass numbers (ticket T1) so the record holds the whole bypass that
  ran; no scorer reads them yet.
- Parking finish tolerances: already one source, the task registry
  (`parking_events.py:14-15` reads `uamc_task.tasks.bay_pose`).
- Basic numbers: already one source, the Basic scene recorded in
  `session.json` (`basic_*` parameters with no code default).
- Standstill speed and dwell, cruise speed, stop target, sensor timeout:
  already in `session.json` `limits`, which the scorers read.
- Scorer-only judgements, not mission numbers: `MAX_TRUTH_GAP_S`,
  `STOP_LINE_BEFORE_M`/`AFTER_M`, `hold_motion_limit_m` 0.05, the 0.05 m
  stopping tolerance in `HOLD_CLEARANCE_LIMIT_M`, the `+ 0.3` m slack in
  `held_short_of_obstacle`, `parking_events.STANDSTILL_WINDOW_S`.
- Mission only, no scorer copy: `route_bypass_horizon_m`, the
  `departure_contact_m` margin, `route_finish_tolerance_m`.
- `basic_events.py` and `practice_events.py` re-state no mission number and
  are not changed.

## Decision: one source

**`ros2_ws/src/uamc_bringup/config/route_rules.yaml`.** The launch validates
it, passes it unchanged to `practice_mission` as ROS parameters, and records
the same dict in `session.json` as `route_rules`. It is read only for route
tasks (`tasks.route(task)`). Its keys are the mission's parameter names. The
mission declares them **with no code default**, so a launch that leaves one
out stops the node. This is the Basic precedent ("Every Basic number ... is a
required session parameter with no code default", `uamc_mission/README.md`,
T8f-c audit finding 1). The scorers read the recorded `route_rules`. A
recording made before B3b has no `route_rules`, so the scorers use today's
values from one table, `scorer_core.LEGACY_ROUTE_RULES`.

So the value the mission ran with and the value the scorer reads come from
the same dict in the same launch. The C++ struct defaults stay in pure-logic
types (`BypassGeometry`, `RouteBypassConfig`, `RouteObstruction::Config`,
`StopTargetLimits`), because Basic and the unit tests use them, but the
route-task node never falls back to them.

Rejected:

- **Add the keys to `practice_limits.yaml`.** That file is strict
  (`_LIMIT_DOUBLES`), shared with the physical Qualification launch, and
  passed to every node. These are route-task rules, not run limits. Adding
  them would also change every Qualification and Basic `session.json` and
  the physical launch tests.
- **Task registry (`uamc_task`, like `bay_pose`).** Mission and scorer would
  both read the *installed* file, and nothing would be recorded per session,
  so an old recording would be scored with today's values. It would also add
  C++ fields to `TaskDefinition` for numbers that are shared by every route
  task, not owned by one task.
- **Course manifest per-task block (`course_intermediate.json`).** These are
  mission rules for any route task on any course, not scene data. A physical
  route task (B12) has no sim manifest.
- **Keep code defaults on the mission parameters.** This leaves a second copy
  that a launch omission would silently use. It is rejected by the Basic
  precedent above.

## Rules

- **No behaviour change.** Every value stays as it is. Each ticket is
  neutral. If an item turns out to change a verdict or driving, or is much
  bigger than described, stop that item and report.
- **One commit per ticket**, in the order T1 to T4. Each commit leaves a
  working launch: T1 passes the parameters before T2 requires them.
  `git revert <commit>` is every ticket's fallback (revert later tickets
  first: T4, then T3, then T2).
- **Check written first.** For each ticket, write the named test and see it
  fail (or, for an identity check, pass) **before** the edit. Then make the
  edit and see the test pass.
- **Qualification and Basic behaviour do not change.** No Qualification or
  Basic session, node parameter or scorer path changes: the block is written
  only for route tasks, and `basic_events.py` and `practice_events.py` are
  not touched. `test-scorer-compat.sh` is therefore **not** needed. If
  `basic_events.py`, `practice_events.py`, `score_basic`, `score_practice` or
  an archived `.msg` does change, stop and report; then
  `./scripts/test-scorer-compat.sh` must be run.
- **Physical launch unchanged.** `physical_practice.settings_document` runs
  Qualification only and has no route task, so it gets no `route_rules`.
  B12 (route tasks on the car) adds it there through the same YAML.
- Every run goes through `./scripts/run-logged.sh` into
  `~/.local/state/uamc/runs/HHMM-B3b-<what>.log` (the user watches
  `tail -F ~/.local/state/uamc/runs/*.log`). Run one background task per
  run, with no watcher or polling loops. Never run Gazebo. Build with
  `UAMC_BUILD_JOBS=2` and `--ctest-jobs 2`.
- Known red: `route_reference_config_test`. Known flakes (record them, do not
  chase them): `ekf_synthetic_test` under load, and `test_terminal_continuity`
  and `mission_authority_contract_test` in the parallel pass. A failing test
  is run alone once before it is called real.
- Evidence directory: `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B3b`.

## T0. Install and the identity baseline (no commit)

Status: `[x]` (INSTALL `/home/sreer/.cache/uamc-ros-ws/c9bd746db125/install`; logs `1443-B3b-T0-build`, `1450-B3b-rescore-before`: `total 22`; the 7 qual and basic outputs equal their B1 `score.json` (`cmp`). `rescore.sh` runs without `set -u`, which the ROS setup script cannot take; `compare.sh` holds the compare step)

1. Build this worktree's incremental install at `c7a64bd`, before any edit:

   ```bash
   cd /home/sreer/projects/uamc-b3b
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Take `INSTALL=<Incremental output path>/install` from the log's
   `Incremental output:` line. Every later step reuses it.

2. Write `$EVID/rescore.sh` (outside the repository). It rescores the 22 B1
   recordings with the scorers **from this worktree's source**:

   ```bash
   #!/bin/bash
   # rescore.sh INSTALL OUT: score every B1 recording with the worktree's scorer source into OUT/<mode>-<case>.json
   set -uo pipefail
   install=$1; out=$2
   src=/home/sreer/projects/uamc-b3b/ros2_ws/src/uamc_bringup
   b1=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B1-baseline
   mkdir -p "$out"
   unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
   source /opt/ros/jazzy/setup.bash
   source "$install/local_setup.bash"
   export PYTHONPATH=$src:$PYTHONPATH
   n=0
   for score in $(find "$b1" -name score.json | sort); do
     dir=$(dirname "$score"); case=$(basename "$dir"); mode=$(basename "$(dirname "$(dirname "$dir")")")
     rec=$(ls -d "$dir"/20*Z-* | head -1)
     case $mode in
       qual)
         case $case in nominal) expect=completed;; input_loss) expect=faulted;; *) expect=cancelled;; esac
         python3 "$src/scripts/score_practice" "$rec" --expect "$expect" > "$out/$mode-$case.json";;
       basic) python3 "$src/scripts/score_basic" "$rec" --probe "$dir/check.json" > "$out/$mode-$case.json";;
       *) python3 "$src/scripts/score_$mode" "$rec" --probe "$dir/check.json" > "$out/$mode-$case.json";;
     esac
     echo "RESCORED $mode-$case exit $?"; n=$((n + 1))
   done
   echo "total $n"
   ```

   A non-zero scorer exit is a failed verdict, not an error. Only the bytes
   are compared.

3. Score the baseline with the base commit's scorers:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   ```

   Pass: `total 22`. Also check that the 7 `qual-*` and `basic-*` outputs equal
   their B1 `score.json` byte for byte (`cmp`), as in B3a.
   **The B1 `score.json` files of the 15 route recordings are not the
   baseline.** B3a added `no_lane_departure` to them. Their baseline is
   `$EVID/before`.

Compare step used by T3 and T4 (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-<T>-rescore.log bash -c '
  bash "$0/rescore.sh" "$1" "$0/after-$2" && same=0 &&
  for f in "$0"/before/*.json; do
    if cmp -s "$f" "$0/after-$2/$(basename "$f")"; then echo "SAME $(basename "$f")"; same=$((same+1));
    else echo "DIFF $(basename "$f")"; fi; done; echo "total 22 same $same"; [ "$same" = 22 ]' \
  "$EVID" "$INSTALL" <T>
```

Pass: `total 22 same 22`.

## T1. Route rules file, recorded and passed to the mission (bringup)

Status: `[x]` (`420b417`; red: 22 route rows of the new launch test failed and the new `test_effective_session` import failed (`1450-B3b-T1-red`, `-red2`); check `1452-B3b-T1-launch`: only the known red) · Kind: neutral (new record, unchanged values).

**Files:** new `ros2_ws/src/uamc_bringup/config/route_rules.yaml`;
`uamc_bringup/effective_session.py`; `launch/practice.launch.py`;
`test/test_course_task_setup.py`; `test/test_effective_session.py`;
`ros2_ws/src/uamc_bringup/README.md`.

**Tests first** (they fail before the edit):

- `test_course_task_setup.py`: extract the assembly part of `effective_setup`
  into `assemble(tmp_path, monkeypatch, task, argument, case)`, returning
  `(built, settings)`. `effective_setup` calls it, and the fixture JSON is
  unchanged. Add `test_route_tasks_record_the_route_rules_they_pass_to_the_mission`,
  parametrized over `ROWS`:
  - For a route task (`tasks.route(task)`):
    `settings['route_rules'] == yaml.safe_load(<installed share>/config/route_rules.yaml)`,
    and one dict in `built['practice_mission']['parameters']` equals it.
  - For `obstacle_stop`: no `route_rules` key in `settings`, and no mission
    parameter dict holds `crosswalk_release_window_m`.
  - Also assert `not tasks.route('basic_heat')`, so the Basic gate holds by
    construction.
- `test_effective_session.py`: `test_route_rules_yaml_validates` (the source
  file passes `validate_route_rules` and returns an equal dict). Add
  parametrized refusals with `ValueError`: a missing key, an extra key, an
  `int` value (`1`), zero, a negative value, `nan`, and the bypass order
  broken (`route_bypass_return_start_m` ≥ `route_bypass_length_m`).

**Edit:**

- `config/route_rules.yaml`. Carry the provenance comments over from the
  mission (the window's `cw_east_road` reason, "T12, sim, provisional"; Q-6
  for the tolerance):

  ```yaml
  # Route-task mission rules (sim, provisional). The one source: practice.launch.py passes these to
  # practice_mission as parameters (no code default) and records them in session.json as
  # `route_rules`; the course scorers read them from there (B3b).
  crosswalk_release_window_m: 1.5
  route_bypass_hold_distance_m: 0.5
  route_bypass_offset_m: 0.10
  route_bypass_length_m: 2.55
  route_bypass_shift_out_end_m: 0.83
  route_bypass_return_start_m: 1.52
  route_bypass_aligned_lateral_m: 0.06
  ```

- `effective_session.py`: add `_ROUTE_RULE_DOUBLES` (the seven keys) and
  `validate_route_rules(rules)`. It uses `_keys(rules, _ROUTE_RULE_DOUBLES,
  'route_rules.yaml')` and `_number(..., types=(float,), positive=True)` for
  each key (`_number` already refuses `nan` and infinities). It also requires `0 <
  route_bypass_shift_out_end_m < route_bypass_return_start_m <
  route_bypass_length_m <= 3.0`, which is Basic's rule. It returns `dict(rules)`.
- `practice.launch.py` in `assemble`, right after `effective = load(...)`
  (before `claim_domain`, so a bad file stops the launch before any directory
  exists):
  `route_rules = validate_route_rules(read_config(own_share / 'config/route_rules.yaml', yaml.safe_load)) if tasks.route(task) else None`.
  After the `if course:` block, add `if route_rules: settings['route_rules'] = route_rules`.
  In the `drive` node list, append `([route_rules] if executable == 'practice_mission' and route_rules else [])`
  as the **last** parameter entry, a separate dict so the existing
  `parameters[0]` and `parking_bay` lookups are unchanged.
- README "Sim-only route tasks": `session.json` gets `route_rules`, its source
  and that the mission and `score_intermediate` read it.

The mission ignores the three keys it does not yet declare (unused
overrides). The five `route_bypass_*` keys it declares today receive their
current default values, so driving is unchanged.

**Check:**

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T1-launch.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_bringup --ctest-jobs 2
```

Pass: `course_task_setup_test` (24 fixture rows unchanged plus the new rows)
and `effective_session_test` green. Only the known red may fail. No rescore:
no scorer changed.

Commit: `feat(bringup): route rules file recorded in the session and passed to the mission (B3b T1)`.

## T2. Mission reads the route rules with no code default (uamc_mission)

Status: `[x]` (`a1dbb06`; red: the 3 new mission cases failed (`1457-B3b-T2-red`); check `1458-B3b-T2-mission`: only the known red) · Kind: neutral (same values, now required).

**Files:** `src/practice_mission.cpp`; `include/uamc_mission/crosswalk_route.hpp`;
`src/route_obstruction.hpp` (comment only); `test/test_practice_mission_run.cpp`;
`ros2_ws/src/uamc_mission/README.md`.

**Tests first** (`test_practice_mission_run.cpp`):

- Move the fixture's override list into a free function
  `mission_overrides(bool signal)` used by `PracticeMissionRun::SetUp`. Add
  `{"crosswalk_release_window_m", 1.5}` to it. The key is unused by
  `obstacle_stop`.
- `TEST_F(SignalMissionRun, TheCrosswalkReleaseWindowIsTheSessionsParameter)`:
  `EXPECT_DOUBLE_EQ(mission_->get_parameter("crosswalk_release_window_m").as_double(), 1.5)`.
  It fails before the edit, because the parameter is not declared.
- `TEST(PracticeMissionRouteRules, ARouteTaskWithoutItsReleaseWindowDoesNotStart)`:
  - Create its own `rclcpp::Context` initialised with `test_domain_id(79)`, as
    the fixture does.
  - Use `mission_overrides(true)` without `crosswalk_release_window_m`.
  - Assert `EXPECT_ANY_THROW(uamc::make_practice_mission(options))`.
  - Shut the context down.

  A second case passes `0.0` and expects a throw.

**Edit:**

- In the `if (route_rules)` block, next to `route_finish_tolerance_m`:
  `crosswalk_release_window_m_ = declare_parameter<double>("crosswalk_release_window_m");`.
  Add it to the existing validation (finite and > 0) with the existing
  `std::invalid_argument` style.
- In the handler factory, pass `crosswalk_release_window_m_` in place of
  `kCrosswalkReleaseWindowM`.
- Delete `kCrosswalkReleaseWindowM` from `crosswalk_route.hpp`. Its comment
  now lives in `route_rules.yaml`. Leave a one-line pointer to the
  parameter.
- In `setup_route_bypass`, declare the five `route_bypass_*` parameters with
  `declare_parameter<double>(name)` and no default. Add
  `config.aligned_lateral_m = declare_parameter<double>("route_bypass_aligned_lateral_m");`,
  with that value finite and > 0 added to the existing check.
- Update the `route_obstruction.hpp:38-40` comment: the value comes from the
  session's `route_rules`. Keep the struct default, which unit tests use.
- Mission README: replace the `kCrosswalkReleaseWindowM` reference with the
  parameter. List the route rule parameters as required session parameters,
  with the source `uamc_bringup/config/route_rules.yaml`.

**Check:**

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T2-mission.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Pass: `practice_mission_node_test` green with the new cases, and
`course_task_setup_test` still green. Only the known red and flakes may fail.
Not covered by a node test: the five required `route_bypass_*` and the
aligned-lateral parameter (only Intermediate declares them). T1's launch test
shows the launch passes them, and the post-merge Intermediate case shows the
node starts.

Commit: `refactor(mission): route rules are session parameters with no code default (B3b T2)`.

## T3. Scorers read the recorded route rules (bringup scorers)

Status: `[x]` (`47aa644`; red: 5 new cases failed (`1502-B3b-T3-red`); `1503-B3b-T3-pytest` 59 passed; `1503-B3b-T3-rescore` total 22 same 22; `1503-B3b-T3-bringup`: only the known red) · Kind: neutral (identity rescore).

**Files:** `uamc_bringup/scorer_core.py`; `scripts/score_intermediate`;
`test/test_scorer_core.py`; `test/test_route_events.py`;
`ros2_ws/src/uamc_bringup/README.md`.

**Tests first:**

- `test_scorer_core.py`:
  - `test_a_recording_without_route_rules_scores_with_todays_values`:
    `core.route_rules({}) == core.LEGACY_ROUTE_RULES`, with the seven legacy
    values asserted literally.
  - `test_a_recording_with_route_rules_is_scored_with_its_own`: a settings
    dict with `route_rules` holding other values (window 2.0, hold 0.6, offset
    0.12, length 2.75, aligned 0.05) returns them.
  - `test_a_number_a_recording_lacks_is_todays`: a partial block is merged
    over the legacy table.
- `test_route_events.py`: replace
  `test_the_intermediate_scorer_holds_the_return_to_the_missions_own_tolerance`
  (load the script as that test does) with:
  - `obstruction_numbers(core.LEGACY_ROUTE_RULES) == {'hold_distance_m': 0.5, 'min_offset_m': 0.05, 'return_by_m': 1.95, 'return_tolerance_m': 0.06}`,
    compared exactly.
  - With the other values: `{0.6, 0.06, 2.15, 0.05}`, using `pytest.approx`.
  - `release_window_s(rules, settings)` returns
    `(1.5 + 0.30 + 0.22) / 0.16` for the legacy rules and a settings dict with
    that profile and those limits, and uses 2.0 when the rules say so.

**Edit:**

- `scorer_core.py`:

  ```python
  # The mission's route rules for a recording made before B3b, which does not hold them (the
  # values the mission ran with then; config/route_rules.yaml is their source since).
  LEGACY_ROUTE_RULES = {'crosswalk_release_window_m': 1.5, 'route_bypass_hold_distance_m': 0.5,
                        'route_bypass_offset_m': 0.10, 'route_bypass_length_m': 2.55,
                        'route_bypass_shift_out_end_m': 0.83, 'route_bypass_return_start_m': 1.52,
                        'route_bypass_aligned_lateral_m': 0.06}

  def route_rules(settings):
      """The route rules the mission ran with: the recording's `route_rules`, any number it lacks
      being the legacy value."""
      return {**LEGACY_ROUTE_RULES, **settings.get('route_rules', {})}
  ```

- `score_intermediate`:
  - Delete `CROSSWALK_RELEASE_WINDOW_M`, `OBSTRUCTION_HOLD_DISTANCE_M`,
    `MIN_BYPASS_OFFSET_M`, `RETURN_BY_M` and `RETURN_TOLERANCE_M`, and their
    comments.
  - Add `RETURN_BEFORE_BYPASS_END_M = 0.60`. Comment: the obstacle is about
    0.80 m past the departure (front 0.30 plus hold 0.5), and the car must be
    back 0.20 m after the bypass ends.
  - Add `obstruction_numbers(rules)`. It returns `hold_distance_m` =
    `route_bypass_hold_distance_m`, `min_offset_m` =
    `route_bypass_offset_m / 2`, `return_by_m` =
    `round(route_bypass_length_m - RETURN_BEFORE_BYPASS_END_M, 6)` (rounded to
    1 µm, so 2.55 gives exactly the former 1.95), and `return_tolerance_m` =
    `route_bypass_aligned_lateral_m`.
  - Add `release_window_s(rules, settings)`, the same expression as today with
    the rules' window, in the same order of operations.
  - `score()` calls `rules = route_rules(recording.settings)` once and uses
    both functions.
- README: `RETURN_TOLERANCE_M` becomes "the recorded
  `route_bypass_aligned_lateral_m`, or 0.06 m for an older recording".

**Check, in order:**

1. Scorer pytest from source (no build):

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T3-pytest.log bash -c '
     unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH
     source /opt/ros/jazzy/setup.bash; source "$0/local_setup.bash"
     export PYTHONPATH=/home/sreer/projects/uamc-b3b/ros2_ws/src/uamc_bringup:$PYTHONPATH
     python3 -m pytest /home/sreer/projects/uamc-b3b/ros2_ws/src/uamc_bringup/test/test_scorer_core.py \
       /home/sreer/projects/uamc-b3b/ros2_ws/src/uamc_bringup/test/test_route_events.py -q' "$INSTALL"
   ```

2. Identity: the compare step with `<T>` = `T3`. Pass: `total 22 same 22`.
3. `UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T3-bringup.log ./scripts/test-ros.sh --incremental --packages-above uamc_bringup --ctest-jobs 2`.

Commit: `refactor(bringup): score_intermediate reads the recorded route rules (B3b T3)`.

## T4. Route margin and stop distance (mission and scorers)

Status: `[x]` (`1232da4`; red: 3 new scorer cases failed and the validation test failed at collection (`1507-B3b-T4-red`, `-red2`); the C++ cases were not run red, the missing constructor argument is a compile error; `1508-B3b-T4-pytest` 216 passed; `1509-B3b-T4-rescore` total 22 same 22; `1517-B3b-T4-mission2`: only the known red. `1513-B3b-T4-mission` also failed `roundabout_events_test` (its fixture had no `limits`; fixture fixed, `1517-B3b-T4-roundabout-alone` 8 passed)) · Kind: neutral (same value, now a session parameter). It can
be reverted on its own.

**Files:** `config/route_rules.yaml`; `effective_session.py`
(`_ROUTE_RULE_DOUBLES`); `scorer_core.py` (`LEGACY_ROUTE_RULES`);
`signal_events.py`; `crosswalk_events.py`; `route_events.py`;
`uamc_mission/include/uamc_mission/yield_handler.hpp`, `src/yield_handler.cpp`,
`include/uamc_mission/signal_handler.hpp`, `src/signal_handler.cpp`,
`src/practice_mission.cpp`; tests `test_yield_handler.cpp`,
`test_signal_handler.cpp`, `test_practice_mission_run.cpp`,
`test_signal_events.py`, `test_crosswalk_events.py`, `test_scorer_core.py`,
`test_effective_session.py`; both package READMEs.

**Tests first:**

- `test_yield_handler.cpp`: `TEST(YieldHandler, TheRouteMarginIsTheSessionsNumber)`.
  Use `crosswalk()` (line 1.0, stop distance 0.52) with an occupied zone at
  `at(0.40)`. The default margin 0.15 gives target 0.45 and `Wait`. A handler
  built with `StopTargetLimits{0.30, 0.0}` as its new last argument gives
  target 0.60, so `EXPECT_NE(..., HoldDirective::Wait)`. It fails to compile
  before the edit (red).
- `test_signal_handler.cpp`: the same idea on `RedAtTheStopLineRequestsAStop`'s
  set-up (rear axle 0.35, stop distance 0.54). Margin 0 gives target
  0.65 > 0.54, so not `Wait`.
- `test_practice_mission_run.cpp`: add `{"route_margin_m", 0.15}` to
  `mission_overrides`. Add one `SignalMissionRun` assertion that
  `route_margin_m` is declared as 0.15. A missing value refuses the start, as
  in T2.
- `test_signal_events.py`: add `'limits': {'stop_target_m': 0.22}` to the
  `recording` fixture (data only). New
  `test_hold_clearance_limit_is_the_recorded_stop_distance_and_margin`: with
  the fixture and no `route_rules` the limit
  `== 0.52 + 0.15 + 0.05` exactly (today's `HOLD_CLEARANCE_LIMIT_M`), and with
  `route_rules: {'route_margin_m': 0.25}` it is approx 0.82.
- `test_crosswalk_events.py`: `hold_reach` with and without a recorded
  `route_margin_m`. Add `'limits': {'stop_target_m': 0.22}` to its fixture if
  needed.
- T1's validation test and T3's legacy-table test gain the key.

**Edit:**

- YAML: `route_margin_m: 0.15` (comment: subtracted from a route-only stop
  distance; a few matcher route-position sigmas; provisional). Add it to
  `_ROUTE_RULE_DOUBLES` and to `LEGACY_ROUTE_RULES`.
- `YieldHandler` and `SignalHandler`: a last constructor argument
  `StopTargetLimits limits = {}`, kept as a member `limits_`; `propose` uses
  it instead of the local `const StopTargetLimits limits;`.
- `practice_mission.cpp`: in the route block, declare
  `stop_target_limits_.route_margin_m = declare_parameter<double>("route_margin_m");`
  (finite and ≥ 0, else refuse). `reach_m` (line 375) uses it. Pass
  `stop_target_limits_` to the Signal, Roundabout, Crosswalk and StopLine
  handlers; the Roundabout yield needs the explicit `0.0, false` before it.
  Basic is untouched.
- `signal_events.py`: delete `ROUTE_MARGIN_M` and `HOLD_CLEARANCE_LIMIT_M`.
  Add `HOLD_TOLERANCE_M = 0.05` and `hold_clearance_limit(settings)`,
  evaluated as
  `settings['profile']['footprint_front'] + settings['limits']['stop_target_m'] + route_rules(settings)['route_margin_m'] + HOLD_TOLERANCE_M`
  in this order: for 0.300, 0.22, 0.15 that is the former
  `0.7200000000000001`. Its two callers (`signal_events.py:61`,
  `route_events.py:230`) use
  `event.get('hold_clearance_limit_m', hold_clearance_limit(recording.settings))`.
- `crosswalk_events.hold_reach`: `route_rules(recording.settings)['route_margin_m']`
  first in the sum, as today.

**Check, in order:** the scorer pytest command of T3 with
`test_signal_events.py test_crosswalk_events.py test_scorer_core.py test_route_events.py`
(log `B3b-T4-pytest`); the compare step with `<T>` = `T4` (pass
`total 22 same 22`); then

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B3b-T4-mission.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

(This also tests `uamc_bringup`.)

Commit: `refactor: route margin is a recorded session rule read by mission and scorers (B3b T4)`.

## After merge (coordinator)

- **Rescore the 22 B1 recordings** on the merged `increment-3` with T0's
  script (`before` = outputs at `c7a64bd`). Pass: 22 same.
- **One sim case: `./scripts/test-sim.sh intermediate --cases nominal`** on
  one incremental install, domain 50. Why: the launch now writes a new
  session block and the mission now *requires* route parameters. Only a live
  route launch shows that the node starts with them (unit tests cover the
  signal task, not the bypass parameters) and that `score_intermediate` reads
  a real recorded `route_rules`. Pass:
  - the case passes with the same checks passing as the B1 nominal verdict
    (metrics differ: it is a new run);
  - its `session.json` holds `route_rules`;
  - rescoring that recording reproduces its `score.json`.

  The nominal case covers the crosswalks, signal, stop lines, roundabout,
  bypass and parking, so every route rule is read.
- **No `qual`, `basic` or other route modes.** Qualification and Basic
  sessions get no block and no new parameter. T1's `obstacle_stop` row and
  the `tasks.route` gate prove this, and their scorers are byte-identical in
  the rescore. The signal, roundabout and parking tasks use the same launch
  line and the same parameters as Intermediate. B14 runs every mode.
- `test-scorer-compat.sh`: not needed (see Rules).

## Close

The implementer ticks each ticket, records commit IDs and log names here, and
reports to the coordinator. The coordinator appends the B3b record to the
post-T12 plan.
