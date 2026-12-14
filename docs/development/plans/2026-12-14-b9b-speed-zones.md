# B9b speed zones from the overlay plan

2026-12-14. Task plan for item **(b)** of step **B9** (group **G7**, rules) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
planned at `fcbef62` on `increment-3`. Siblings: [B9a](2026-12-14-b9a-crosswalk-rule.md)
(crosswalks) and [B9c](2026-12-14-b9c-authority-bay-finish.md) (authority bay
check). Each is its own reviewable unit with its own revert.

**Sequencing.** After [B8b](2026-12-14-b8b-route-estimate-and-latches.md) and
after B9a are merged into `increment-3`: T5 here edits `practice_mission.cpp`
(route setup and the route-runner construction) beside B8b T5's
`route_camera_stop_lines` and B9a T4's `crosswalk_full_stop`. Start from the
merged `increment-3` and keep their lines. Suggested worktree
`/home/sreer/projects/uamc-b9b`, branch `b9b-speed-zones`.

Sources:
- the post-T12 plan's B9 row (b), AR5 ("Concurrent constraints and trace"),
  the AR5 evidence row, rule 6 (data-gated features) and the Q-5 answer
  ("build speed zones now ... enter at the front bumper, leave at the rear
  bumper, keep the authority `max_speed` as the ceiling. A limit above cruise
  raises nothing");
- review D-1 and [scenario trace](../reviews/2026-12-13-scenario-trace.md)
  S-18 and S-32 (speed part);
- REQ-COMB-02 in [system requirements](../../design/system-requirements.md).

This work is sim only. Gazebo is not run here. The coordinator runs the sim
cases under [After merge](#after-merge-coordinator).

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that.

## What already exists (do not rebuild)

- **The encoding.** A zone of kind `speed` with a `speed_limit` rule and
  `speed_mps` (`z_ring_speed`, 0.5 m/s on the ring). `CourseSnapshot::speed_limits()`
  maps each edge to its lowest limit (`snapshot.hpp:110-112`); recordings
  carry it in `course_view.json` (`snapshot.speed_limits`, `[{edge, speed_mps}]`)
  together with `planned_route.edges`.
- **Edge-tagged route spans.** `ArcLengthPath::spans()` (one span per run of
  points from the same edge); `uamc_course::lane_spans` (B8a) turns a zone's
  edges into route runs, the model for this plan's `speed_spans`.
- **The arbiter.** The minimum speed cap wins and names `cap_owner`; the
  decision record keeps every proposal, so a cap that does not win is still
  recorded.
- **The standing proposal.** `TaskRunner::tick(..., standing)` appends one
  adapter proposal after the live handlers (S-16's lane obstacle).
- **The ceiling.** Mission caps at `cruise_speed_mps` (0.16) and refuses a
  cruise above `max_speed` (0.24); authority enforces its own limit. Nothing
  here changes either.

## Problem

- **S-18, AR5, REQ-COMB-02.** No code reads a speed limit. The runner has only
  the sequenced stack, so a cap cannot stay in force across a hold and a
  maneuver (D-1).
- **No verdict.** No scorer judges speed against a zone.
- **Narration.** A cap owner becomes the narrator when nothing holds
  (`arbiter.cpp`, narrator choice). The narrator's activity is the mission
  phase that scorers read (`bypass`, `verify_lane_return`, ...) and that feeds
  the task-state epoch, which authority joins on. A speed zone that won the
  cap would rename the phase.

## Decision

- **`speed_spans` (uamc_course).** Every contiguous run of speed-limited
  route edges, split where the limit changes, with its zone ID, route
  `[begin, end]` and limit. A route with none gets none.
- **`Proposal::narrates`** (default `true`). The arbiter chooses the narrator
  among narrating proposals only (a hold owner, else the lowest narrating cap,
  else the path owner, else the first narrating proposal, else the first
  proposal). `cap_owner` is still whoever has the lowest cap. With every
  proposal narrating (all of today's), nothing changes.
- **Standing handlers in `TaskRunner`** (AR5: "extend `TaskRunner` so an
  applicable range constraint can contribute across sequenced groups").
  `add_standing(handler)`: proposes every live tick after the sequenced stack
  and before the adapter's `standing` proposal; never pruned, never counted as
  the stack, not settled (a constraint has nothing to settle).
- **`SpeedZoneHandler`** (uamc_mission). A Constraint that is never done and
  never narrates. For each span in route order:
  - **in** when the front `route_s + footprint_front` reaches
    `begin − route_margin`;
  - **out** when a guarded rear reaches `end + route_margin`. The guarded
    position is `min(route_s, last + max_speed × dt + 0.02)`, so a forward
    snap of the estimate cannot end the cap early. The rear is
    `guarded − footprint_rear`;
  - without a route cursor (not localised, frozen), it keeps its last state;
  - while in, it proposes `speed_cap_mps = min(limit, cruise)`, but only when
    the limit is below cruise: a limit at or above cruise **raises nothing and
    caps nothing**. Its phase is `speed_zone`, its narrative
    `"Speed zone <id>: <limit> m/s"`.
- **Data gate.** The mission adds the handler only when the route has a span
  whose limit is below cruise. On today's tasks the only zone is
  `z_ring_speed` at 0.5 m/s, so no task gets the handler until T5's zone.
- **A practice zone** `z_bottom_road_speed`, 0.12 m/s, on the bottom road
  from edge 1279 to edge 1263 (route `s` about 21.06 to 27.45 on the
  Intermediate route). It covers the `sl_bottom_road` full stop (s 23.13) and
  the bypass stretch, so one Intermediate run exercises the cap through a hold
  and a maneuver (AR5). No other task's route uses these edges.
- **The verdict.** `route_events.speed_zone_check`, called by every course
  scorer: per speed span on the planned route (computed by the scorer from the
  recorded `speed_limits` and `planned_route`, not from mission output),
  while any part of the truth footprint is inside the span, the truth speed
  over 0.2 s stays at or below the limit plus 0.02 m/s. Event ID = the zone
  ID; check `within_speed_limit`; metrics `max_speed_mps`, `speed_limit_mps`.

## Amendment 1 (coordinator, 2026-12-14): tolerances relaxed by the user

The user accepted the defaults and asked for small margins not to fail
scores or tests. Two numbers change from the text above; nothing else.

- `SPEED_TOLERANCE_MPS` is **0.03** (was 0.02): the controller decelerates
  from 0.16 cruise into a 0.12 cap and truth speed comes from differenced
  poses, so a brief small overshoot at zone entry is physical, not a fault.
- The stop-and-report ceiling on `max_speed_mps` (T4, the five rescored
  files) is **0.19** and is a *report*, not a failure (was 0.18).

At merge, a sim case failing a *new* verdict by a hair (≤ 0.01 m/s over the
relaxed tolerance) is reported with the measurement; it is not silently
widened further and not reverted without the coordinator saying so.

## Decisions needed

| Item | Default built here | Needs |
| --- | --- | --- |
| The arena's speed zone, position and limit | A practice zone on the bottom road, 0.12 m/s | The user knows where it is: replace the practice zone's edges and limit (data only, T5). |
| Speed tolerance in the verdict | 0.02 m/s over the limit, speed over 0.2 s | The Brief's or the officials' tolerance, when known. |
| Authority checks zone speeds itself | No: authority keeps its global `max_speed` only. | Whether the independent gate should also hold the zone limit (a later item, like B9c for the bay). |

## Rules

- **Kind per ticket:**

  | Ticket | Kind | Identity or expected change |
  | --- | --- | --- |
  | T1 `speed_spans` | Neutral (unused) | Rescore 22 same. |
  | T2 `narrates`, standing handlers | Neutral | Rescore 22 same; every arbiter and runner test unchanged. |
  | T3 `SpeedZoneHandler` | Neutral (unused) | Rescore 22 same. |
  | T4 speed-zone verdict | One new verdict | **Expected diff in exactly 5 files:** `roundabout-empty`, `roundabout-exit1`, `roundabout-exit2`, `roundabout-wait` and `intermediate-nominal` each gain one event `z_ring_speed` (`within_speed_limit` true, `speed_limit_mps` 0.5) because their routes drive ring edge 1372 (roundabout) or the ring (Intermediate). Nothing else in them changes; the other 17 are the same. |
  | T5 mission wiring and practice zone | Behaviour (Intermediate only) | Rescore against T4's output: 22 same (old recordings have no practice zone). |
  | T6 docs | Docs | None. |

- **Stop and report** on any of these:
  - a rescore result other than the one named for the ticket;
  - any speed above today's anywhere (a cap above cruise, a changed
    `cruise_speed_mps`, `max_speed` or authority limit);
  - any change to Qualification or Basic code or behaviour;
  - a changed mission phase name or a changed `TaskState` field;
  - an existing `test_arbiter.cpp` or `test_task_runner.cpp` test needing a
    change;
  - a `speed_spans` span on the signal or parking route;
  - any step below that says so.
- **One commit per ticket**, T1 to T6, exactly the files listed. Fallback:
  `git revert <commit>`. The behaviour fallback is reverting T5 alone (no task
  gets the handler; the verdict still judges `z_ring_speed`).
- **Red first.** Write the ticket's tests, run them, see the new ones fail.
- **Runs.** Every run through `./scripts/run-logged.sh` into
  `~/.local/state/uamc/runs/HHMM-B9b-<what>.log`; foreground, one at a time;
  never Gazebo. `UAMC_BUILD_JOBS=2`, `--ctest-jobs 2`; one build on the
  machine at a time (ask the coordinator).
- **Known red:** `route_reference_config_test`. **Known flakes:**
  `ekf_synthetic_test` under load; `test_terminal_continuity` and
  `mission_authority_contract_test` in the parallel pass.
- Skills: `tdd`, `codebase-design`. Context7: none needed (no new library API).
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B9b`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` — no commit; build `0915-B9b-T0-build.log`; baseline `0923-B9b-rescore-before.log`, 22/22 identical to B9a.

As [B9a T0](2026-12-14-b9a-crosswalk-rule.md#t0-install-helper-scripts-and-the-identity-baseline-no-commit),
with `uamc-b9b` in the `sed` and `B9b` in the log names. The baseline is
B9a's `$EVID/before` (B9a changes no B1 verdict). Pass: `total 22`, no `DIFF`.

## T1. Route speed spans (uamc_course)

Status: `[x]` — `3e802de`; red `0924-B9b-T1-red.log`; gate `0924-B9b-T1-green.log` (known `route_reference_config_test` and approved unrelated `physical_practice_launch_test` failures); unit `0934-B9b-T1-unit.log` passed; `0933-B9b-T1-rescore.log`, 22/22 same.

Kind: **neutral** (nothing calls it yet).

Files:
- `ros2_ws/src/uamc_course/include/uamc_course/speed_spans.hpp` (new)
- `ros2_ws/src/uamc_course/src/speed_spans.cpp` (new)
- `ros2_ws/src/uamc_course/CMakeLists.txt`
- `ros2_ws/src/uamc_course/test/test_course_route.cpp`

### Tests first

In `test_course_route.cpp`, beside `LaneSpans.*`, using the same route
helper:

```cpp
TEST(SpeedSpans, TheIntermediateRouteDrivesTheRingZoneOnce)
{
  // Intermediate: start_route via 318, 333 to 227. The ring edges 1372 .. 1362 in route order.
  const auto spans = speed_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 1U);
  EXPECT_EQ(spans[0].zone_id, "z_ring_speed");
  EXPECT_DOUBLE_EQ(spans[0].speed_mps, 0.5);
  EXPECT_GT(spans[0].begin_s_m, 8.22);   // after sl_ring_318
  EXPECT_LT(spans[0].end_s_m, 17.68);    // before sl_junction_north
  EXPECT_LT(spans[0].begin_s_m, spans[0].end_s_m);
}

TEST(SpeedSpans, TheRoundaboutRouteDrivesOneRingEdge) { /* start_ring_318 via 318 to 405: one span, edge 1372 */ }
TEST(SpeedSpans, TheSignalAndParkingRoutesHaveNone) { /* both empty */ }
TEST(SpeedSpans, AChangeOfLimitSplitsARun)
{
  // A copy of the overlay with a second speed zone of 0.3 on edges 1371 and 1369 (lower than 0.5):
  // three spans, 0.5 / 0.3 / 0.5, contiguous (each end equals the next begin within 1e-6).
}
```

(Write the overlay copy in the test as the B8a lane-span tests or the
snapshot tests build modified overlays; if none does, load the YAML, append
the zone in code, and build the snapshot from it.)

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_course course_route_test 'SpeedSpans.*'
```

### Edit

`speed_spans.hpp`:

```cpp
/// One run of the route on edges with the same speed limit (B9, S-18). Route arc length, metres.
struct SpeedSpan
{
  std::string zone_id;  // the `speed` zone that sets this limit on the run's first edge
  double begin_s_m = 0.0;
  double end_s_m = 0.0;
  double speed_mps = 0.0;
};

/// Every contiguous run of speed-limited edges on the route, in route order, split where the
/// limit changes (`CourseSnapshot::speed_limits`, the lowest limit on each edge).
std::vector<SpeedSpan> speed_spans(const CourseSnapshot & course, const ArcLengthPath & path);
```

`speed_spans.cpp`: walk `path.spans()` in order; for each span whose edge has
a limit, extend the current run when it has the same limit and starts within
`JOIN_TOLERANCE_M` of the run's end, else start a run. `zone_id` is the first
zone of kind `speed` listing that edge whose `speed_limit` equals the edge's
limit. Add the source to the library in `CMakeLists.txt` beside
`src/lane_spans.cpp`.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T1-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_course --ctest-jobs 2
```

Then the compare step (`compare.sh $EVID "$INSTALL" T1`). Pass: all pass apart
from the known red and flakes, `total 22 same 22`.

Commit:

```
course: route speed spans from the overlay's speed zones (B9b T1, S-18)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T2. Non-narrating proposals and standing handlers

Status: `[x]` — `19048a7`; reds `0934-B9b-T2-red.log`, `0935-B9b-T2-red-runner.log`, `0935-B9b-T2-red-runner2.log`; green `0936-B9b-T2-green.log`; `0937-B9b-T2-rescore.log`, 22/22 same. Coordinator approved focused green check.

Kind: **neutral** (no handler uses either yet).

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/rule_handler.hpp`
- `ros2_ws/src/uamc_mission/src/arbiter.cpp`
- `ros2_ws/src/uamc_mission/include/uamc_mission/task_runner.hpp`
- `ros2_ws/src/uamc_mission/test/test_arbiter.cpp`
- `ros2_ws/src/uamc_mission/test/test_task_runner.cpp`

### Tests first

`test_arbiter.cpp`:

- `ANonNarratingCapWinsTheCapButNotTheNarrative`: a lane handler proposing
  no cap with phase `lane_follow`, and a non-narrating `speed_zone` with cap
  0.12: `speed_mps` 0.12, `cap_owner` `speed_zone`, `narrator` the lane
  handler, narrative the lane handler's.
- `ANarratingCapStillNarratesBesideALowerNonNarratingCap`: a bypass at cap
  0.14 (narrating) and `speed_zone` at 0.12: cap 0.12 owned by `speed_zone`,
  narrator `bypass`.
- `AHoldOwnerStillNarratesOverANonNarratingCap`.

`test_task_runner.cpp`:

- `AStandingHandlerProposesAcrossTheSequence`: a runner with script
  `{"a", "b"}` whose handler `a` finishes on the second tick; a standing
  handler (a test Constraint capping at 0.1, never done) is in
  `arbiter.proposals` on every tick before and after `a` is pruned, after the
  sequenced proposals and before an adapter `standing` proposal.
- `AStandingHandlerIsNotTheSequence`: with only a standing handler left and
  the script exhausted, the runner latches its exhausted reason exactly as
  without one.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission arbiter_test 'Arbiter.*Narrat*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T2-red-runner.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission task_runner_test '*Standing*'
```

### Edit

1. `rule_handler.hpp`, `Proposal`:

   ```cpp
   // False: the proposal never narrates the tick (a standing constraint such as a speed zone,
   // B9). Its cap still counts and is still the cap of record; the tick's activity, which is the
   // mission phase and feeds the task-state epoch, stays the sequenced handlers'.
   bool narrates{true};
   ```

2. `arbiter.cpp`: keep `cap_winner` as today; also track
   `narrating_cap` (the lowest cap among `narrates` proposals, ties to the
   earlier, as `cap_winner`). The narrator:

   ```cpp
   const Proposal * first_narrating = nullptr;
   for (const auto & proposal : proposals) {
     if (proposal.narrates) {first_narrating = &proposal; break;}
   }
   const Proposal * narrator = hold_winner ? hold_winner : narrating_cap ? narrating_cap :
     path_winner ? path_winner : first_narrating ? first_narrating :
     proposals.empty() ? nullptr : &proposals.front();
   ```

   When every proposal narrates, `narrating_cap == cap_winner` and
   `first_narrating == &proposals.front()`: today's result. The steerer
   expression is unchanged.
3. `task_runner.hpp`:

   ```cpp
   // A constraint that applies across the task's sequence (AR5, D-1: a speed zone). It proposes
   // on every live tick after the sequenced handlers and before the adapter's standing proposal.
   // It is never pruned, never counts as the sequence and is not settled.
   void add_standing(std::unique_ptr<RuleHandler<Evidence>> handler)
   {
     standing_.push_back(std::move(handler));
   }
   ```

   In `tick`, after `stack_.propose(...)` and only when `handlers_live`:
   append `handler->propose(input, evidence)` for each standing handler, then
   the adapter `standing` proposal as today. Member
   `std::vector<std::unique_ptr<RuleHandler<Evidence>>> standing_;`.
   `stack_.settle` matches proposals to stack handlers by index
   (`proposals[i]` for `handlers_[i]`), so proposals appended after the stack
   are ignored, as the adapter proposal is today. Keep the standing proposals
   after the stack's.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T2-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Then the compare step with `T2`. Pass: all pass apart from the known red and
flakes, `total 22 same 22`.

Commit:

```
mission: standing constraints that cap without narrating (B9b T2, AR5, D-1)

Proposal::narrates (default true) keeps a standing constraint's cap out
of the tick's narrative, which is the mission phase and feeds the
task-state epoch. TaskRunner::add_standing adds a handler that proposes
across the task's sequence and is never pruned.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T3. The speed zone handler

Status: `[x]` — `1b5826f`; red `0938-B9b-T3-red.log`; green `0938-B9b-T3-green.log`; `0938-B9b-T3-rescore.log`, 22/22 same. Coordinator approved focused green check.

Kind: **neutral** (not yet created by the mission).

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/speed_zone_handler.hpp` (new)
- `ros2_ws/src/uamc_mission/src/speed_zone_handler.cpp` (new)
- `ros2_ws/src/uamc_mission/CMakeLists.txt`
- `ros2_ws/src/uamc_mission/test/test_speed_zone_handler.cpp` (new)

### Tests first

`test_speed_zone_handler.cpp` (new gtest `speed_zone_handler_test`, linked to
`practice_driving`). Handler with one span `{"z_speed", 10.0, 14.0, 0.12}`,
cruise 0.16, front 0.30, rear 0.10, route margin 0.15, max speed 0.24; input
`HandlerInput{now, std::nullopt, RouteCursor{...route_s...}, route_s}` at
100 ms steps:

| Test | Expect |
| --- | --- |
| `CapsFromTheFrontBumperBeforeTheZone` | No cap at `s` 9.54 (front 9.84 < 9.85); cap 0.12 at 9.56. |
| `HoldsTheCapUntilTheRearBumperHasLeft` | Driven at 0.16 m/s: still 0.12 at 14.20 (rear 14.10 < 14.15); none at 14.26. |
| `AForwardSnapDoesNotEndTheCapEarly` | At 13.0, then one tick later `s` 14.5: still capped (guarded 13.044); capped until the guarded rear passes 14.15 at no more than 0.24 m/s. |
| `NoRouteKeepsTheLastState` | Inside at 12.0, then three ticks with `route` empty: still capped; outside at 9.0, then empty: no cap. |
| `ALimitAtOrAboveCruiseCapsNothing` | Span limit 0.5 (and 0.16): inside, `speed_cap_mps` empty; never done. |
| `ItNeverNarratesAndIsNeverDone` | `narrates` false, `kind` Constraint, `done()` false after the last span; phase `speed_zone`. |
| `TwoSpansInOrder` | Spans 0.12 at 10..14 and 0.10 at 20..22: each applies in turn; none between. |

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T3-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission speed_zone_handler_test '*'
```

(A missing header is red; add the test target first.)

### Edit

```cpp
// The route's speed zones as one standing constraint (B9, S-18, AR5): in from when the front
// bumper reaches a span (less the route margin), out once the rear bumper has left it (plus the
// margin), judged on a position that cannot jump forward faster than the car can drive. Caps at
// the zone's limit only when that is below cruise: a zone never raises the speed.
class SpeedZoneHandler : public RuleHandler<RouteEvidence>
{
public:
  struct Config
  {
    double cruise_mps;
    double max_speed_mps;     // the mission's max_speed: how fast the guarded position may advance
    double footprint_front_m;
    double footprint_rear_m;
    double route_margin_m;
  };
  SpeedZoneHandler(std::vector<uamc_course::SpeedSpan> spans, Config config);
  const char * id() const override {return "speed_zone";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return false;}
};
```

State: `next_` (index of the first span not yet left), `inside_`,
`guarded_s_` and `last_ns_` (unset until the first cursor). Each tick with a
cursor: `guarded_s_ = first ? s : min(s, guarded_s_ + max_speed × dt + 0.02)`;
if not inside and `s + front ≥ spans[next_].begin − margin`, inside; if
inside and `guarded_s_ − rear ≥ spans[next_].end + margin`, leave and
`++next_` (then test the next span on the same tick). The proposal: handler
`speed_zone`, kind Constraint, `narrates = false`, phase `speed_zone`;
inside with limit < cruise: `speed_cap_mps = limit`, narrative
`{"speed_zone", "Speed zone <id>: <limit> m/s"}`; otherwise no cap and
narrative `{"speed_zone", "No speed zone"}`.

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T3-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Then the compare step with `T3`. Pass: `total 22 same 22`.

Commit:

```
mission: a standing speed zone handler (B9b T3, S-18, AR5)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T4. A speed-zone verdict on every course scorer

Status: `[x]` — `a8cb20d`; red `0939-B9b-T4-red.log`; greens `0943-B9b-T4-green.log` (fixture failure), `0944-B9b-T4-green2.log` passed; `0944-B9b-T4-rescore.log`, 22/17 same, five expected passing events only. Max speeds: empty 0.16194, exit1 0.16193, exit2 0.16095, wait 0.16184, Intermediate 0.16230 m/s.

Kind: **one new verdict**.

Files:
- `ros2_ws/src/uamc_bringup/uamc_bringup/route_events.py`
- `ros2_ws/src/uamc_bringup/scripts/score_intermediate`
- `ros2_ws/src/uamc_bringup/scripts/score_signal`
- `ros2_ws/src/uamc_bringup/scripts/score_roundabout`
- `ros2_ws/src/uamc_bringup/scripts/score_parking`
- `ros2_ws/src/uamc_bringup/test/test_route_events.py`

### Tests first

`test_route_events.py`, with the file's synthetic recordings (50 Hz truth)
on a snapshot that has a speed zone:

- `test_route_speed_spans_follow_the_planned_route`: on the real Intermediate
  snapshot (`course_view.json`-shaped; reuse the fixture the bus-lane tests
  load, or build it from the overlay as `test_route_events.py` does), the
  ring span lies between `s` 8.22 and 17.68 and is one span.
- `test_a_car_within_the_limit_passes`: 0.10 m/s through a 0.12 zone:
  `within_speed_limit` true, `max_speed_mps` about 0.10.
- `test_a_car_over_the_limit_anywhere_in_the_zone_fails`: 0.16 m/s with the
  rear bumper still inside: false.
- `test_speed_before_the_front_enters_is_not_judged`: 0.16 m/s until the
  front reaches the zone, 0.10 inside: true.
- `test_a_route_without_speed_zones_records_nothing`: no events added.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T4-red.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_route_events.py -k speed
```

### Edit

1. `route_events.py`:

   ```python
   SPEED_TOLERANCE_MPS = 0.02   # provisional, until the Brief or the officials give one
   SPEED_WINDOW_S = 0.2


   def route_speed_spans(snapshot):
       """Contiguous runs of the planned route's speed-limited edges, split where the limit changes,
       as (zone_id, begin_s, end_s, limit): from the recorded per-edge limits, independently of the
       mission. Each edge's ends are placed on the path in route order (a forward search, as
       `route_times` does), so a route that passes a place twice is read in order."""


   def speed_zone_check(recording, ledger, begin, end):
       """REQ-COMB-02 (B9, S-18): while any part of the truth footprint is inside a speed span, the
       truth speed over SPEED_WINDOW_S stays at or below the limit plus SPEED_TOLERANCE_MPS. One
       event per span, named for its zone (`<zone>@<n>` from the second span of the same zone)."""
   ```

   A footprint part is inside a span when the route `s` of its front
   (`s + footprint_front`) is at or after `begin_s` and of its rear
   (`s − footprint_rear`) at or before `end_s`; take `s` for each truth sample
   with the forward search of `route_times`. Record `max_speed_mps`,
   `speed_limit_mps`, `within_speed_limit`. Zone ID: the snapshot zone of
   kind `speed` that lists the span's first edge.
2. Each scorer calls `route_events.speed_zone_check(recording, ledger, <same
   begin and end as its bus_lane_check>)` right after `lane_departure_check`.

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T4-green.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_route_events.py test_roundabout_events.py \
  test_crosswalk_events.py test_signal_events.py
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T4-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" T4
```

Pass: tests pass; `total 22 same 17` (`compare.sh` exits non-zero, expected here), and the five named files differ **only** by the
added `z_ring_speed` event, passing, `speed_limit_mps` 0.5. Check with:

```bash
for f in roundabout-empty roundabout-exit1 roundabout-exit2 roundabout-wait intermediate-nominal; do
  python3 -I -c "import json,sys; a=json.load(open(sys.argv[1])); b=json.load(open(sys.argv[2]));
e=b['events'].pop('z_ring_speed'); assert a==b and e['pass'] and e['metrics']['speed_limit_mps']==0.5, sys.argv[2]
print('ok', sys.argv[2], e['metrics'])" $EVID/before/$f.json $EVID/after-T4/$f.json; done
```

Any other difference, a failing `z_ring_speed` or a `max_speed_mps` above
0.18 (the controller exceeding cruise): stop and report.

Commit:

```
scorers: a speed-zone verdict on every course task (B9b T4, REQ-COMB-02, S-18)

Each route speed span, computed from the recorded per-edge limits and
the planned route, is judged from truth: while any part of the
footprint is inside, the speed over 0.2 s stays within the limit plus
0.02 m/s. The four roundabout recordings and Intermediate nominal gain
a passing z_ring_speed event (0.5 m/s, above cruise).

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T5. The mission obeys speed zones; a practice zone on the bottom road

Status: `[x]` — `ade121c`; red `0947-B9b-T5-red.log`; `0947-B9b-T5-unit.log` caught old span count, `0948-B9b-T5-green.log` caught two fixture expectations plus two approved unrelated baseline reds. Coordinator approved updating both extra test files and focused retests: `0956-B9b-T5-focused.log` (failed before correcting assertion), `0956-B9b-T5-focused2.log` and `0956-B9b-T5-pytest.log` passed; `0956-B9b-T5-rescore.log`, 22/22 same as T4.

Kind: **behaviour** (Intermediate only; the practice zone is on its route
alone). **B8b T5 and B9a T4 edit `practice_mission.cpp`: rebase onto the
merged `increment-3` first.**

Files:
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_course/test/data/practice_intermediate_section_overlay.yaml`
- `ros2_ws/src/uamc_course/test/test_course_route.cpp`
- `ros2_ws/src/uamc_mission/README.md`

### Tests first

`test_course_route.cpp`:

- `SpeedSpans.TheIntermediateRouteHasThePracticeZoneOverTheStopLineAndTheBypass`:
  two spans; the second is `z_bottom_road_speed`, 0.12, begins within 0.05 m
  of the start of edge 1279 on the route (about 21.06) and ends within 0.05 m
  of the end of edge 1263 (the bypass stretch's end, about 27.45); it
  contains the route `s` of `sl_bottom_road` and the whole
  `z_bypass_bottom_road` run.
- `SpeedSpans.TheSignalAndParkingRoutesHaveNone` (from T1) still passes.
- Update T1's `TheIntermediateRouteDrivesTheRingZoneOnce` to look up the ring
  span by zone ID (it is now one of two).

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T5-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_course course_route_test 'SpeedSpans.*'
```

### Edit

1. Overlay, after `z_ring_speed`:

   ```yaml
   # A practice speed zone (B9, Q-5): the bottom road from the T at node 245 past the bypass
   # stretch, over the sl_bottom_road stop and the bypass, so one Intermediate run holds the cap
   # through a hold and a maneuver (AR5). Provisional: the arena's zone replaces it (the user knows
   # where it is; it has a sign). Only the Intermediate route drives these edges.
   - id: z_bottom_road_speed
     kind: speed
     edges: [1279, 1278, 1277, 1276, 1275, 1274, 1273, 1272, 1271, 1270, 1269, 1268, 1267,
             1266, 1265, 1264, 1263]
     rules:
       - {type: speed_limit, params: {speed_mps: "0.12"}}
   ```

   If the snapshot refuses a `speed` zone overlapping the `lane_following` or
   `bypass_stretch` zones, stop and report.
2. `practice_mission.cpp`:
   - keep `max_speed` (today a local in the constructor) as a member
     `max_speed_mps_`;
   - in route setup beside `lane_spans_`:
     `speed_spans_ = uamc_course::speed_spans(*route_->course, *route_->path);`
   - after `route_runner_ = std::make_unique<TaskRunner<RouteEvidence>>(...)`:

     ```cpp
     // B9 (S-18, AR5): the route's speed zones cap across the whole task. Data-gated: only a route
     // with a limit below cruise gets the handler; a limit above cruise would raise nothing.
     if (std::any_of(speed_spans_.begin(), speed_spans_.end(), [&](const auto & span) {
         return span.speed_mps < drive_limits_.cruise_speed_mps;}))
     {
       route_runner_->add_standing(std::make_unique<SpeedZoneHandler>(speed_spans_,
         SpeedZoneHandler::Config{drive_limits_.cruise_speed_mps, max_speed_mps_,
           footprint_front_m_, footprint_rear_m_, route_margin_m_}));
     }
     ```

     (use the member that holds the route margin, as the yield binding does).
3. `uamc_mission/README.md`, route tasks: "Speed zones (B9, S-18): a route
   with a `speed` zone below cruise gets a standing `speed_zone` constraint
   that caps from when the front bumper reaches the zone until the rear bumper
   has left it, across holds and maneuvers; it never narrates and never raises
   the speed. The decision record names it as `cap_owner` when it wins."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T5-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_course --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-T5-rescore.log \
  bash $EVID/rescore.sh "$INSTALL" $EVID/after-T5
for f in $EVID/after-T4/*.json; do cmp "$f" $EVID/after-T5/$(basename "$f") || echo "DIFF $(basename "$f")"; done
```

Pass: all pass apart from the known red and flakes; no `DIFF` against T4.

Commit:

```
mission: route speed zones cap across the task; a practice zone (B9b T5, Q-5, AR5)

A route with a speed zone below cruise gets one standing speed_zone
constraint: in at the front bumper, out once the rear bumper has left,
held across holds and maneuvers, never raising the speed. A practice
zone of 0.12 m/s on the bottom road covers the sl_bottom_road stop and
the bypass stretch; only the Intermediate route drives it.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T6. Interface and decisions

Status: `[x]` — `abef201`; `git diff --check` passed; docs only, no red or rescore.

Kind: **docs**.

Files:
- `docs/design/interface-control.md`
- `docs/wiki/2026-12-10-increment-03-decisions.md`

Edit:
1. IF-REFERENCE or the route-task section: speed zones (kind `speed`,
   `speed_limit`), the standing constraint, entry and exit by bumper, the
   cap never above cruise, `cap_owner` `speed_zone` in the decision record,
   phases unchanged.
2. Decisions log, implementation log: a dated entry (2026-12-14, B9b, commit
   IDs): D-1 extended with standing constraints; the practice zone is
   provisional; the tolerance and authority's role are open.

Check: `git diff --check`. Commit:

```
docs: speed zones in the interface (B9b T6)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- **Practice data.** The zone and limit are placeholders until the arena's
  zone is entered.
- **Intermediate runs get longer**, about 13 s (6.4 m at 0.12 instead of 0.16
  m/s).
- **Authority does not check zone speeds** (its `max_speed` stays the only
  limit it enforces).
- **No speed-sign detection** (the class list has no speed sign; S-18's camera
  half).
- **A speed above cruise is never used.** A zone above cruise records and
  scores but caps nothing, by the no-speed-increase rule.

## After merge (coordinator)

On one incremental install `$I` of the merged `increment-3`, one at a time,
domain 50:

1. Rescore the 22 B1 recordings against B9b's `$EVID/after-T4` output. Pass: 22 same.
2. Sims:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-sim-intermediate.log \
     ./scripts/test-sim.sh intermediate --install-base "$I" --domain 50 --cases nominal,bypass_blocked
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B9b-sim-roundabout.log \
     ./scripts/test-sim.sh roundabout --install-base "$I" --domain 50 --cases empty
   ```

   | Case | Exercises | Expected |
   | --- | --- | --- |
   | `intermediate nominal` | The zone spanning the `sl_bottom_road` full stop and the bypass, held through both (AR5) | Pass; new events `z_ring_speed` and `z_bottom_road_speed`, both `within_speed_limit`; `z_bottom_road_speed` `max_speed_mps` at most 0.14. Decision records in the zone name `speed_zone` as `cap_owner` whenever its cap is the lowest, and the phases (`approach_stop_line`, `bypass`, `verify_lane_return`, ...) are the same as before. Run about 13 s longer. |
   | `intermediate bypass_blocked` | The cap through the refused bypass's hold | Pass, `z_bottom_road_speed` within the limit. |
   | `roundabout empty` | Data gate: no handler (0.5 above cruise) | Pass, unchanged apart from the `z_ring_speed` event. |

   From the nominal bag, confirm in `/mission/decision_record` that `speed_zone`
   proposals appear in the records on both sides of the `sl_bottom_road` hold
   and the bypass (the cap held across the hold and the maneuver). Record it
   in the B9 entry.
3. `signal` and `parking` are not rerun: their routes have no speed span (T1's
   test).

## Close

The implementer ticks each ticket and records its commit ID, red and green log
names and rescore result, then reports to the coordinator.
