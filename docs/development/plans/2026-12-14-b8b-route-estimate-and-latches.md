# B8b lane-corrected route estimate, entry latch, camera stop line and dead-reckoning plan

2026-12-14. Task plan for the second half of step **B8** (group **GL**) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md).
It starts after [B8a](2026-12-14-b8a-lane-source.md) is merged into
`increment-3`: T3 and T4 use B8a's `uamc_course::lane_spans` and its task
declarations. The coordinator names the worktree and branch; the suggested
ones are `/home/sreer/projects/uamc-b8` on a new branch `b8b-route-estimate`
from the merged `increment-3`. Planned at `7be529e`.

Sources:
- [scenario trace](../reviews/2026-12-13-scenario-trace.md) gaps **S-8**
  (the matcher has no lane input for the sideways position), **S-21** (a
  forward snap while held commits a roundabout entry), **S-22** (no camera
  stop-line distance on routes) and **S-23** (a long stretch with no
  landmark);
- the post-T12 plan's B8 row ("S-21 and S-23 into GL with C4") and its open
  decision **D10** (traffic side and where the stop bars are painted; "gate
  any camera stop-line input on a route on this answer");
- [interface control](../../design/interface-control.md) IF-OBSERVATIONS
  and IF-STATE, and the `uamc_localization` README ("Not done: no
  lane-tracker input for d and psi").

This work is sim only: nothing here is car evidence. Gazebo is not run here.
The coordinator runs the sim cases named under
[After merge](#after-merge-coordinator).

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that: do not work around it.

## What already exists (do not rebuild)

- `RouteProgress` already has `d_valid`, `d_m`, `psi_valid` and `psi_rad`,
  and `RouteLocalizer` already carries `d_`, `psi_` and `lateral_valid_`
  after a start or a line-like snap, with `anchor_map_from_odom` and the
  0.4 m blend (D3).
- `decide_stop_target(camera_distance_m, expected, input, limits)` already
  has the camera branch (a camera line within `camera_agreement_m` 0.30 m of
  the route's distance is used). Basic uses it. Route handlers pass
  `std::nullopt`.
- `SignalHandler` latches its crossing only while `permitted` (a fresh green
  and a clear exit), so a snap while held at red does not commit it. S-21 is
  in `YieldHandler` only.
- The matcher already reports DEAD_RECKONING with the reason
  `no accepted snap for X m` and faults the run through the mission.

## Problem

- **S-21.** `YieldHandler::propose` latches `entered_` on position alone:
  `route_valid && along_track_m + footprint_front_m_ >= line_.hold_s_m()`,
  even while it is holding. A forward snap of the route estimate while the
  car stands at the yield line (ring occupied, crosswalk occupied, stop line)
  moves `along_track_m` past the line. The handler then says "entered", never
  holds again, and the car drives into an occupied ring. The roundabout,
  every route crosswalk and every route stop line use this handler.
- **S-23.** The matcher faults a run after `dead_reckoning_after_m` of travel
  without an accepted snap (10 m by default, 13 m for Intermediate). Nothing
  checks at setup that the route's landmarks are close enough for that limit.
  A route with a longer gap would fault mid-run, every run. Measured landmark
  pass gaps (`*-B8-plan-landmark-gaps.log`):

  | Route | Longest gap between landmark passes | Limit |
  | --- | --- | --- |
  | Intermediate (`start_route` via 318, 333 to 227) | 9.46 m (`sl_ring_318` at 8.22 to `sl_junction_north` at 17.68) | 13 m |
  | Signal (`start_route` via 56 to 330) | 2.12 m | 10 m |
  | Roundabout exit1, exit2 | 1.16 m, 2.28 m | 10 m |
  | Parking (`start_bays` via 230 to 226) | 0.82 m | 10 m |

  The longest gap between snaps actually accepted on the B7b nominal run was
  7.73 m (signs are seen ahead).
- **S-8.** The matcher measures `d` and `psi` only at the start and for 1 m
  after a line-like snap. Between snaps `map -> odom` carries any sideways
  error the odometry builds up, so the course reference is placed beside the
  real lane. After B8a the lane steers on spans, but at each handoff back to
  the course reference the car steers to where the matcher thinks the lane
  is. The lane observation measures the sideways offset and heading directly.
- **S-22.** Route stop distances come only from the route position less
  `route_margin_m`. The camera's stop-line distance is not wired. On the
  arena it may not help: the route's stop lines were mirrored for keep-left
  (T12), four of them are not painted, and the white mark detector does not
  read the course scene's full-width bars (perception README). D10 is open.

## Decision

**S-21 (T1).** `YieldHandler` commits entry only when its own previous
proposal was not a hold. A car held at the line stays held after a forward
snap until a fresh clear view releases it. Then the next tick past the line
commits entry. A first proposal (no previous one) behaves as today. No
change to `SignalHandler`.

**S-23 (T2).** The policy:
1. A route is checked at matcher start: the longest stretch between landmark
   passes (route start and end included) must not exceed
   `dead_reckoning_after_m`. Otherwise the matcher refuses to start, naming
   the stretch: `course matcher: route s 8.22 to 17.68 m (9.46 m) has no
   landmark; dead_reckoning_after_m is 9.0 m`. All current routes pass (table
   above).
2. In a run, DEAD_RECKONING stays a fault, as today. The car does not carry
   on by the lane camera alone while dead reckoning. That is the safe
   default; continuing on the lane is a user decision that needs C4 data on
   the car's odometry drift (see [Decisions needed](#decisions-needed)).
3. The reason keeps the travel: `no accepted snap for X m` (already there).

**S-8 (T3, T4).** The matcher takes the lane observation as a measurement of
`d` and `psi`, and only `d` and `psi`; `s` is still corrected by landmarks
only:
- the lane path (`base_link`) gives the lane centre line by a least-squares
  straight fit to its points with `0 < x <= 0.8 m` (at least 5 points):
  `y = c + b x`. With `theta = atan(b)`: `d = -c cos(theta)` and
  `psi = -theta` (the inverse of the mission's `route_alignment`);
- it is applied only inside a lane span (B8a's `lane_spans`), while the
  estimate is Acquiring or Localised and not frozen, when
  `|d| <= 0.15 m` and `|psi| <= 0.35 rad`, when the observation is no older
  than 0.25 s against the newest odometry, and at most once per 0.10 m of
  travel;
- applying it sets `d_` and `psi_`, marks them valid for
  `lateral_valid_travel_m` again, and re-anchors `map -> odom` (blended over
  `correction_blend_m`, as a snap is);
- data gate: the matcher reads the lane only for a task that declares
  `LaneTracker` and a route with lane spans. The launch passes `task` to the
  matcher for that (it reads the registry itself; one owner).

**S-22 (T5).** Wired and off:
- `RouteEvidence` gains `std::optional<double> stop_line_m` and
  `std::int64_t stop_line_stamp_ns`;
- `StopTargetLimits` gains `bool route_camera_lines{false}`. One helper,
  `route_camera_line(evidence, input, limits, timeout_ns)`, returns the
  camera distance only when the switch is on and the observation is fresh;
- `YieldHandler` and `SignalHandler` pass it to `decide_stop_target` instead
  of `std::nullopt`. Basic's handlers are untouched;
- the mission parameter `route_camera_stop_lines` (default false, set by no
  launch) turns it on. Only then does the mission subscribe to
  `/perception/course_features` on a route task and fill the evidence from a
  valid `stop_line_observed` in `base_link`.

It stays off until D10 is answered and a perception producer reads the
course bars (B11 or C3). No route session publishes `course_features` today.

## Decisions needed

These are not guessed here. Each has a safe default that this plan builds.

| Item | Default built here | Needs |
| --- | --- | --- |
| S-22 activation | `route_camera_stop_lines` false | The D10 answer (traffic side, where the bars are painted), then a perception producer for course bars (B11 or C3). |
| S-23 continue on the lane while dead reckoning | Dead reckoning faults the run | A user decision, with C4's measured odometry drift on the car. |

## Rules

- **Kind per ticket:**

  | Ticket | Kind | Identity or expected change |
  | --- | --- | --- |
  | T1 S-21 latch | Behaviour (only after a snap while held) | Rescore 22 same; no current sim case snaps while held. |
  | T2 S-23 setup check | Neutral for current routes | Rescore 22 same; every current route passes the check. |
  | T3 S-8 localizer | New function, unread | Rescore 22 same. |
  | T4 S-8 matcher | Behaviour (`signal_junction`, `roundabout`, `intermediate`) | Same verdicts expected; `d` and `psi` valid on spans. |
  | T5 S-22 wiring | Neutral (off everywhere) | Rescore 22 same. |
  | T6 docs | Docs | None. |

- **Stop and report** on any of these:
  - any rescore `DIFF`;
  - any change to a Qualification or Basic code path or behaviour
    (`basic_handlers.*` must not change);
  - any speed change;
  - a change to `basic_events.py`, `practice_events.py`, `score_basic`,
    `score_practice`, any scorer or any `.msg`;
  - a change to an existing row of `uamc_bringup/test/data/course_task_setup.json`;
  - a current route failing T2's check;
  - any step below that says so.
- **One commit per ticket**, T1 to T6 in order, with exactly the files
  listed. Fallback: `git revert <commit>`. The tickets are independent apart
  from T4 needing T3; revert T4 to turn the lane correction off.
- **Red first.** Write the ticket's tests, run them, and see the new ones
  fail. A missing header or function is a compile error, and that counts as
  red.
- **Runs.**
  - Every run goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-B8b-<what>.log`.
  - Run commands in the foreground, one at a time, with no watcher or polling
    loops.
  - Never run Gazebo.
  - Builds use `UAMC_BUILD_JOBS=2`, and gates use `--ctest-jobs 2`.
- **Known red:** `route_reference_config_test` (radius 0.592 m against
  0.411 m).
- **Known flakes:** record these; do not chase them. Run a failing test alone
  once before calling it real.
  - `ekf_synthetic_test` under load;
  - `test_terminal_continuity` and `mission_authority_contract_test` in the
    parallel pass;
  - Basic `stale` and `prohibited` receipt timing, the authority join blip,
    and the recorder missing the perception topics. These three are sim-only.
- Skills: `tdd`, `codebase-design`, `diagnosing-bugs` (T4 if the node test
  misbehaves).
- Context7: nothing here uses a new library API. Use Context7
  (`/ros2/rclcpp`) only if a subscription or parameter call does not compile
  as written.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B8b`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]`

1. Build the worktree's incremental install before any edit:

   ```bash
   cd /home/sreer/projects/uamc-b8
   git log --oneline -1   # must be the merged increment-3 with B8a
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Set `WS` to the path on the log's `Incremental output:` line, and
   `INSTALL=$WS/install`.

2. Copy the B8a helper scripts. Their paths already name `uamc-b8`; if the
   coordinator chose another worktree, change the path with `sed` as B8a's T0
   did.

   ```bash
   mkdir -p $EVID
   B8A=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B8a
   cp $B8A/rescore.sh $B8A/compare.sh $B8A/mission-test.sh $B8A/scorer-pytest.sh $B8A/sim-pytest.sh $EVID/
   grep -n 'uamc-b' $EVID/*.sh
   ```

3. Score the baseline:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   for f in ~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B7b/after-merged/*.json; do
     cmp "$f" $EVID/before/$(basename "$f") || echo "DIFF $(basename "$f")"; done
   ```

   Pass: `total 22`, and no `DIFF` (B8a changed no scorer).

The **compare step** (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-<T>-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" <T>
```

Pass: `total 22 same 22`.

## T1. S-21: a snap while held does not commit a yield-line entry

Status: `[x]`

Kind: **behaviour**, only after a forward snap while the handler holds.

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/yield_handler.hpp`
- `ros2_ws/src/uamc_mission/src/yield_handler.cpp`
- `ros2_ws/src/uamc_mission/test/test_yield_handler.cpp`

### Tests first

`test_yield_handler.cpp` (the `crosswalk()` fixture: the line 1.0 m along,
stop distance 0.52 m, front 0.30 m, so entry is at `along >= 0.70`):

```cpp
TEST(YieldHandler, AForwardSnapWhileHeldDoesNotCommitEntry)
{
  // S-21: held at the hold point with the zone occupied, a route snap moves the estimate past the
  // line. The car has not moved; it stays held until a fresh clear view releases it.
  auto handler = crosswalk();
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Occupied)).hold, HoldDirective::Wait);
  const auto snapped_at = kNow + 50'000'000;
  EXPECT_EQ(handler.propose(at(0.75, snapped_at), zone(Coverage::Occupied, snapped_at)).hold,
    HoldDirective::Wait);
  EXPECT_FALSE(handler.done());
  const auto clear_at = kNow + 100'000'000;
  EXPECT_EQ(handler.propose(at(0.75, clear_at), zone(Coverage::Clear, clear_at)).hold,
    HoldDirective::ReleaseWhenStopped);
  // Released: the next tick past the line commits entry, and nothing holds the car again.
  const auto moving_at = kNow + 150'000'000;
  EXPECT_EQ(handler.propose(at(0.76, moving_at), zone(Coverage::Occupied, moving_at)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
}

TEST(YieldHandler, AForwardSnapWhileHeldAtAStopLineKeepsTheFullStopRule)
{
  // The same for a full-stop line: the snap does not skip the stop or the clear view.
  YieldHandler line(kCrosswalkYield, {uamc_course::StopRule::Stop, 1.0}, "z_cw", 0.52, 0.16, 0.30,
    350'000'000, 0.0, true);
  auto input = at(0.35);
  input.hold_started_ns = kNow - 100'000'000;
  EXPECT_EQ(line.propose(input, zone(Coverage::Clear)).hold, HoldDirective::Wait);
  auto snapped = at(0.75, kNow + 50'000'000);
  snapped.hold_started_ns = kNow - 100'000'000;
  EXPECT_EQ(line.propose(snapped, zone(Coverage::Occupied, kNow + 50'000'000)).hold,
    HoldDirective::Wait);
  EXPECT_FALSE(line.done());
}
```

`OnceTheFrontReachesTheCrosswalkItHandsOn` (a first proposal already past
the line) must keep passing unchanged.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission yield_handler_test 'YieldHandler.AForwardSnap*'
```

### Edit

1. `yield_handler.hpp`: member `bool held_{false};` with the comment "the
   previous proposal held (S-21: a snap while held does not commit entry)";
   update the class comment's "once the front reaches the stop point" line to
   "once the front reaches the stop point while the handler is not holding".
2. `yield_handler.cpp`: the latch becomes

   ```cpp
   if (route_valid && !held_ && input.along_track_m + footprint_front_m_ >= line_.hold_s_m()) {
     entered_ = true;
   }
   ```

   and before `return proposal;`: `held_ = proposal.hold == HoldDirective::Wait;`

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T1-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission yield_handler_test '*' \
  uamc_mission roundabout_handler_test '*' uamc_mission task_runner_test '*'
```

Then the compare step with `T1`. Pass: all pass, and `total 22 same 22`.

Commit:

```
mission: a snap while held does not commit a yield-line entry (B8b T1, S-21)

YieldHandler commits entry only when its previous proposal did not
hold. A car held at the ring, a crosswalk or a stop line stays held
after a forward route snap until a fresh clear view releases it; the
next tick past the line then commits entry. The signal handler already
latches only on a permitted crossing.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T2. S-23: the matcher refuses a route with a longer landmark gap than its dead-reckoning limit

Status: `[x]`

Kind: **neutral for current routes**; a future route with a long gap is
refused at launch with its stretch named.

Files:
- `ros2_ws/src/uamc_localization/include/uamc_localization/route_localizer.hpp`
- `ros2_ws/src/uamc_localization/src/route_localizer.cpp`
- `ros2_ws/src/uamc_localization/src/course_matcher_node.cpp`
- `ros2_ws/src/uamc_localization/test/test_route_localizer.cpp`
- `ros2_ws/src/uamc_localization/test/test_course_matcher_node.cpp`
- `ros2_ws/src/uamc_localization/README.md`

### Interface

```cpp
/// The longest stretch of the route with no landmark pass in it, the route's start and end
/// counting as its bounds (S-23).
struct LandmarkGap
{
  double from_s_m = 0.0;
  double to_s_m = 0.0;
  double length_m() const {return to_s_m - from_s_m;}
};
LandmarkGap longest_landmark_gap(const LandmarkIndex & index, double route_length_m);
```

`LandmarkIndex` gains `const std::map<std::string, Entry> & entries() const`.

### Tests first

`test_route_localizer.cpp`:

```cpp
TEST_F(LocalizerTest, TheLongestLandmarkGapIsBoundedByPassesOrTheRouteEnds)
{
  const LandmarkIndex index(*course, *one_lap);
  const auto gap = longest_landmark_gap(index, one_lap->length());
  std::vector<double> bounds{0.0, one_lap->length()};
  for (const auto & [id, entry] : index.entries()) {
    bounds.insert(bounds.end(), entry.s_m.begin(), entry.s_m.end());
  }
  std::sort(bounds.begin(), bounds.end());
  double longest = 0.0;
  for (std::size_t i = 1; i < bounds.size(); ++i) {longest = std::max(longest, bounds[i] - bounds[i - 1]);}
  EXPECT_NEAR(gap.length_m(), longest, 1e-9);
  for (const double s : bounds) {
    EXPECT_FALSE(s > gap.from_s_m + 1e-9 && s < gap.to_s_m - 1e-9) << s;
  }
}
```

`test_course_matcher_node.cpp`:

```cpp
TEST_F(MatcherNode, ARouteWithALandmarkGapLongerThanTheDeadReckoningLimitIsRefusedByName)
{
  // S-23: the Intermediate route's longest gap is sl_ring_318 (8.22 m) to sl_junction_north (17.68 m).
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"graph_file", kData + "/Competition_track_graph.graphml"},
      {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
      {"start_id", "start_route"},
      {"route_start_id", "start_route"},
      {"route_via", std::vector<std::string>{"318", "333"}},
      {"route_to", "227"},
      {"route_min_radius_m", 0.411},
      {"dead_reckoning_after_m", 9.0},
    });
  try {
    std::make_shared<uamc_localization::CourseMatcher>(options);
    FAIL() << "a 9.46 m landmark gap was accepted with a 9.0 m limit";
  } catch (const std::runtime_error & error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("8.22 to 17.68"), std::string::npos) << what;
    EXPECT_NE(what.find("dead_reckoning_after_m is 9.0"), std::string::npos) << what;
  }
  options.parameter_overrides().back() = rclcpp::Parameter("dead_reckoning_after_m", 13.0);
  EXPECT_NO_THROW(std::make_shared<uamc_localization::CourseMatcher>(options));
}
```

If the measured bounds differ from 8.22 and 17.68 by more than 0.02 m, use
the measured values in the test and record them in Close; more than 0.15 m:
stop and report. If replacing the last override does not compile, build a
second `NodeOptions` with the same list and 13.0.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_localization route_localizer_test 'LocalizerTest.TheLongest*' \
  uamc_localization course_matcher_node_test 'MatcherNode.ARouteWithALandmarkGap*'
```

### Edit

1. `route_localizer.hpp/.cpp`: `LandmarkGap`, `longest_landmark_gap` and
   `LandmarkIndex::entries()`.
2. `course_matcher_node.cpp`, after `localizer_` is made:

   ```cpp
   // S-23: a stretch with no landmark longer than the dead-reckoning limit would fault every run.
   const auto gap = longest_landmark_gap(localizer_->landmarks(), path->length());
   if (gap.length_m() > config.dead_reckoning_after_m) {
     char text[200];
     std::snprintf(text, sizeof(text),
       "course matcher: route s %.2f to %.2f m (%.2f m) has no landmark; dead_reckoning_after_m is %.1f m",
       gap.from_s_m, gap.to_s_m, gap.length_m(), config.dead_reckoning_after_m);
     throw std::runtime_error(text);
   }
   ```

3. `uamc_localization/README.md`: one line under the parameters: "At start
   the matcher refuses a route whose longest stretch without a landmark pass
   exceeds `dead_reckoning_after_m`, naming the stretch (S-23). In a run,
   DEAD_RECKONING still faults; the car does not continue on the lane alone."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T2-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_localization --ctest-jobs 2
```

Then the compare step with `T2`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`. A launch test that now fails at matcher
start means a current route breaks the check: stop and report the message.

Commit:

```
localization: refuse a route with a longer landmark gap than the limit (B8b T2, S-23)

At start the course matcher finds the longest route stretch with no
landmark pass and refuses the route when it exceeds
dead_reckoning_after_m, naming the stretch. Every current route passes
(Intermediate's longest is 9.46 m against 13 m). In a run, dead
reckoning still faults.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T3. S-8: the localizer takes the lane's sideways offset and heading

Status: `[x]`

Kind: **new function, unread** (nothing calls it until T4).

Files:
- `ros2_ws/src/uamc_localization/include/uamc_localization/route_localizer.hpp`
- `ros2_ws/src/uamc_localization/src/route_localizer.cpp`
- `ros2_ws/src/uamc_localization/test/test_route_localizer.cpp`

### Interface

```cpp
/// The car's sideways offset (left positive) and heading error from the lane centre, measured by
/// the lane camera, at `stamp_ns` (B8, S-8).
struct LaneOffset
{
  std::int64_t stamp_ns = 0;
  double d_m = 0.0;
  double psi_rad = 0.0;
};

/// The lane centre in `base_link` (x forward, y left) as a lane offset: a least-squares straight
/// line through the points with 0 < x <= 0.8 m; empty with fewer than 5 such points.
std::optional<LaneOffset> lane_offset_from_points(
  const std::vector<std::pair<double, double>> & points, std::int64_t stamp_ns);
```

`LocalizerConfig` gains:

```cpp
  /// A lane offset is used only up to these bounds, this old against the newest odometry, and at
  /// most once per `lane_every_m` of travel (B8, sim, provisional).
  double lane_max_offset_m = 0.15;
  double lane_max_heading_rad = 0.35;
  double lane_max_age_s = 0.25;
  double lane_every_m = 0.10;
```

`RouteLocalizer` gains:

```cpp
  /// The route runs where a lane offset may be used (B8a `lane_spans`). Empty: never.
  void set_lane_spans(std::vector<uamc_course::LaneSpan> spans);
  /// Use a lane offset for `d` and `psi` (never `s`): inside a lane span, while Acquiring or
  /// Localised and not frozen, within the bounds and age, at most once per `lane_every_m`. Sets
  /// them valid for `lateral_valid_travel_m` and re-anchors `map <- odom` (blended). True when used.
  bool observe_lane(const LaneOffset & lane);
```

### Tests first

`test_route_localizer.cpp` (the rectangle course: edge 1 runs from (0, 0) to
(8, 0), so on it the route's `s` is `x`, and the start is at `s = 0` with
odometry equal to the map):

```cpp
TEST(LaneOffsetFromPoints, AStraightLaneGivesTheCarsOffsetAndHeading)
{
  // The lane centre passes 0.05 m to the car's right at the axle and turns 0.1 rad left.
  const double b = std::tan(0.1);
  std::vector<std::pair<double, double>> points;
  for (double x = 0.25; x <= 0.75 + 1e-9; x += 0.05) {points.push_back({x, -0.05 + b * x});}
  const auto lane = lane_offset_from_points(points, 7);
  ASSERT_TRUE(lane);
  EXPECT_EQ(lane->stamp_ns, 7);
  EXPECT_NEAR(lane->d_m, 0.05 * std::cos(0.1), 1e-9);
  EXPECT_NEAR(lane->psi_rad, -0.1, 1e-9);
  EXPECT_FALSE(lane_offset_from_points({{0.3, 0.0}, {0.4, 0.0}, {0.5, 0.0}, {0.6, 0.0}}, 7));
}

TEST_F(LocalizerTest, ALaneOffsetOnASpanSetsTheOffsetAndMovesMapToOdomSideways)
{
  RouteLocalizer localizer(course, one_lap);
  localizer.set_lane_spans({{"z_lane", 0.0, 6.0}});
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  const std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 1'000'000'000, 2.0, 0.0, 0.0});
  ASSERT_FALSE(localizer.progress().d_valid);  // lapsed after 1 m of travel
  ASSERT_TRUE(localizer.observe_lane({t + 1'000'000'000, 0.05, 0.0}));
  const auto progress = localizer.progress();
  EXPECT_TRUE(progress.d_valid);
  EXPECT_NEAR(progress.d_m, 0.05, 1e-9);
  EXPECT_NEAR(progress.route_s_m, 2.0, 1e-6);
  // The car is 0.05 m left of the route while odometry says it is on it: map <- odom moves left.
  ASSERT_TRUE(localizer.target_map_from_odom());
  EXPECT_NEAR(localizer.target_map_from_odom()->y, 0.05, 1e-6);
  EXPECT_NEAR(localizer.target_map_from_odom()->x, 0.0, 1e-6);
}

TEST_F(LocalizerTest, ALaneOffsetOffASpanOutOfBoundsStaleOrTooSoonIsNotUsed)
{
  RouteLocalizer localizer(course, one_lap);
  localizer.set_lane_spans({{"z_lane", 0.0, 1.5}});
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  const std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 100'000'000, 1.0, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 100'000'000, 0.20, 0.0}));   // beyond 0.15 m
  EXPECT_FALSE(localizer.observe_lane({t + 100'000'000, 0.0, 0.40}));   // beyond 0.35 rad
  EXPECT_FALSE(localizer.observe_lane({t - 200'000'000, 0.05, 0.0}));   // 0.3 s old
  EXPECT_TRUE(localizer.observe_lane({t + 100'000'000, 0.05, 0.0}));
  localizer.update_odometry({t + 200'000'000, 1.05, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 200'000'000, 0.04, 0.0}));   // 0.05 m since the last
  localizer.update_odometry({t + 300'000'000, 1.12, 0.0, 0.0});
  EXPECT_TRUE(localizer.observe_lane({t + 300'000'000, 0.04, 0.0}));
  localizer.update_odometry({t + 400'000'000, 2.0, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 400'000'000, 0.04, 0.0}));   // past the span
  localizer.set_frozen(true);
  localizer.set_lane_spans({{"z_lane", 0.0, 6.0}});
  EXPECT_FALSE(localizer.observe_lane({t + 400'000'000, 0.04, 0.0}));   // frozen
}
```

If `LocalizerTest` names the rectangle path other than `one_lap`, use its
name.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T3-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_localization route_localizer_test '*Lane*'
```

### Edit

1. `route_localizer.hpp`: the declarations above; members
   `std::vector<uamc_course::LaneSpan> lane_spans_;` and
   `std::optional<double> lane_travel_at_;` (travel at the last used lane
   offset). Include `uamc_course/lane_spans.hpp`.
2. `route_localizer.cpp`:
   - `lane_offset_from_points`: fit `y = c + b x` by least squares over the
     points with `0 < x <= 0.8`; `theta = atan(b)`; `d = -c cos(theta)`,
     `psi = -theta`.
   - `observe_lane`: return false unless `started_`, `last_`, not `frozen_`,
     not `lost_`, `status()` is Acquiring or Localised, `s_` inside a span,
     `|d| <= lane_max_offset_m`, `|psi| <= lane_max_heading_rad`,
     `last_->stamp_ns - lane.stamp_ns <= lane_max_age_s * 1e9`, and
     `!lane_travel_at_ || travel_ - *lane_travel_at_ >= lane_every_m`. Then
     `d_ = lane.d_m; psi_ = lane.psi_rad; lateral_valid_ = true;
     lateral_travel_ = 0.0; lane_travel_at_ = travel_; anchor_map_from_odom();`
     and return true.
   - `start` resets `lane_travel_at_`.

### Check

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T3-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_localization route_localizer_test '*'
```

Then the compare step with `T3`. Pass: all pass, and `total 22 same 22`.

Commit:

```
localization: the route localizer takes a lane offset for d and psi (B8b T3, S-8)

lane_offset_from_points turns the lane centre in base_link into the
car's sideways offset and heading error. observe_lane uses it inside a
lane span, within bounds, fresh, at most once per 0.10 m of travel: it
sets d and psi and re-anchors map <- odom, blended. s is still
corrected by landmarks only. Not called yet.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T4. S-8: the matcher reads the lane on tasks that declare it

Status: `[x]`

Kind: **behaviour** on `signal_junction`, `roundabout` and `intermediate`:
`map -> odom` follows the lane sideways on spans.

Files:
- `ros2_ws/src/uamc_localization/src/course_matcher_node.hpp`
- `ros2_ws/src/uamc_localization/src/course_matcher_node.cpp`
- `ros2_ws/src/uamc_localization/test/test_course_matcher_node.cpp`
- `ros2_ws/src/uamc_bringup/launch/practice.launch.py`
- `ros2_ws/src/uamc_bringup/test/test_course_task_setup.py`
- `ros2_ws/src/uamc_localization/README.md`

### Tests first

`test_course_matcher_node.cpp`:

```cpp
TEST_F(MatcherNode, OnlyATaskThatDeclaresTheLaneReadsIt)
{
  const auto options_for = [](const std::string & task) {
      rclcpp::NodeOptions options;
      std::vector<rclcpp::Parameter> overrides{
        {"graph_file", kData + "/Competition_track_graph.graphml"},
        {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
        {"start_id", "start_route"},
        {"route_start_id", "start_route"},
        {"route_via", std::vector<std::string>{"318", "333"}},
        {"route_to", "227"},
        {"route_min_radius_m", 0.411}};
      if (!task.empty()) {overrides.emplace_back("task", task);}
      options.parameter_overrides(overrides);
      return options;
    };
  auto peer = std::make_shared<rclcpp::Node>("matcher_lane_peer");
  auto lane = peer->create_publisher<uamc_interfaces::msg::LaneObservation>("/perception/lane", 5);
  {
    auto matcher = std::make_shared<uamc_localization::CourseMatcher>(options_for("intermediate"));
    EXPECT_EQ(lane->get_subscription_count(), 1U);
  }
  {
    auto matcher = std::make_shared<uamc_localization::CourseMatcher>(options_for(""));
    EXPECT_EQ(lane->get_subscription_count(), 0U);
  }
}
```

If the counts take a moment to settle, spin `peer` for up to 1 s until they
match before the `EXPECT`. If the `Rig` already has a helper that drives
odometry along the route, also add: drive the Intermediate rig to `s = 4.0`
(span B), publish a valid `LaneObservation` whose path is the line 0.05 m to
the car's right (as in T3's first test), and expect the next `RouteProgress`
to have `d_valid` and `d_m` within 0.01 of 0.05.

`test_course_task_setup.py`:

```python
def test_the_course_matcher_is_told_the_task(tmp_path, monkeypatch):
    """B8b: the matcher reads the task's declared sources from the registry (lane correction)."""
    for task, argument, case in (('intermediate', 'intermediate_case', 'nominal'),
                                 ('signal_junction', 'signal_case', 'green')):
        built = launched(tmp_path / task, monkeypatch, task, argument, case)
        assert built['course_matcher']['parameters'][0]['task'] == task
```

Use the file's helpers (`launched`, the `course_matcher` key) as the other
tests do. No row of `course_task_setup.json` changes.

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T4-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_localization course_matcher_node_test 'MatcherNode.OnlyATask*'
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T4-red-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py -k matcher_is_told
```

### Edit

1. `course_matcher_node.cpp`, after `localizer_` is made:

   ```cpp
   // B8, S-8: a task that declares the lane corrects d and psi from it on the route's lane spans.
   const auto * definition = task.empty() ? nullptr : uamc::task::find_task_named(task);
   if (definition && definition->has_reference_source(uamc::task::Source::LaneTracker)) {
     auto spans = uamc_course::lane_spans(*course_, *path);
     if (!spans.empty()) {
       localizer_->set_lane_spans(std::move(spans));
       lane_sub_ = create_subscription<uamc_interfaces::msg::LaneObservation>(
         "/perception/lane", 5,
         [this](uamc_interfaces::msg::LaneObservation::ConstSharedPtr m) {on_lane(*m);});
     }
   }
   ```

   `on_lane`: ignore an invalid observation or one not in `base_link`;
   collect `(x, y)` of the path poses; `lane_offset_from_points(points,
   stamp_ns(m.path.header.stamp))`; if present, `localizer_->observe_lane`.
   No publish here: the next odometry publishes progress and the transform.
   Same QoS as `practice_mission`'s lane subscription (depth 5).
2. `course_matcher_node.hpp`: the `lane_sub_` member and `on_lane`.
3. `practice.launch.py`, the `course_matcher` parameters: add
   `'task': task`. The explicit `start_id` still wins over the task's start.
4. `uamc_localization/README.md`: replace "Not done: no lane-tracker input for
   d and psi" with "A task that declares the lane (B8) corrects `d` and `psi`
   from the lane camera on the route's lane spans (`observe_lane`); `s` is
   corrected by landmarks only."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T4-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_localization --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T4-green-py.log \
  bash $EVID/scorer-pytest.sh "$INSTALL" test_course_task_setup.py
```

Then the compare step with `T4`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`.

Commit:

```
localization: the matcher corrects d and psi from the lane on spans (B8b T4, S-8)

A task that declares the lane has the course matcher read
/perception/lane on the route's lane spans and correct the car's
sideways offset and heading, so map <- odom follows the painted lane and
the course reference lines up with it at each handoff. The launch tells
the matcher its task. Parking and tasks without spans are unchanged.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T5. S-22: the camera stop-line distance on routes, wired and off

Status: `[x]`

Kind: **neutral** (off in every session).

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_evidence.hpp`
- `ros2_ws/src/uamc_mission/include/uamc_mission/stop_target.hpp`
- `ros2_ws/src/uamc_mission/src/stop_target.cpp`
- `ros2_ws/src/uamc_mission/src/yield_handler.cpp`
- `ros2_ws/src/uamc_mission/src/signal_handler.cpp`
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_mission/test/test_stop_target.cpp`
- `ros2_ws/src/uamc_mission/test/test_yield_handler.cpp`
- `ros2_ws/src/uamc_mission/README.md`

### Interface

```cpp
// route_evidence.hpp, RouteEvidence:
  // The camera's distance to a stop line ahead (S-22), and its stamp; used only while
  // `StopTargetLimits::route_camera_lines` is on (off until D10 is answered).
  std::optional<double> stop_line_m;
  std::int64_t stop_line_stamp_ns{0};

// stop_target.hpp, StopTargetLimits:
  // Route handlers use the camera's stop-line distance (S-22). Off until the stop-bar answer (D10)
  // and a perception producer for the course bars; Basic's handlers do not read it.
  bool route_camera_lines{false};

// The camera stop-line distance a route handler may use: the evidence's, when the switch is on
// and it is no older than `timeout_ns`; otherwise none.
std::optional<double> route_camera_line(
  const RouteEvidence & evidence, const HandlerInput & input, const StopTargetLimits & limits,
  std::int64_t timeout_ns);
```

If including `route_evidence.hpp` in `stop_target.hpp` makes a cycle, declare
`route_camera_line` in `route_evidence.hpp` instead and define it in
`stop_target.cpp`.

### Tests first

`test_stop_target.cpp`:

```cpp
TEST(RouteCameraLine, OnlyAFreshDistanceWithTheSwitchOnIsUsed)
{
  RouteEvidence evidence;
  evidence.stop_line_m = 0.50;
  evidence.stop_line_stamp_ns = 1'000'000'000;
  HandlerInput input{1'100'000'000, std::nullopt, std::nullopt, 0.0};
  StopTargetLimits off;
  EXPECT_FALSE(route_camera_line(evidence, input, off, 350'000'000));
  StopTargetLimits on{0.30, 0.15, true};
  EXPECT_EQ(route_camera_line(evidence, input, on, 350'000'000), 0.50);
  input.now_ns = 1'400'000'000;
  EXPECT_FALSE(route_camera_line(evidence, input, on, 350'000'000));
  evidence.stop_line_m.reset();
  input.now_ns = 1'100'000'000;
  EXPECT_FALSE(route_camera_line(evidence, input, on, 350'000'000));
}
```

`test_yield_handler.cpp`:

```cpp
TEST(YieldHandler, WithTheSwitchOnAnAgreeingCameraLineSetsTheHoldPoint)
{
  // The crosswalk is 1.0 m along and the axle at 0.30 m: the route says 0.55 m after the margin,
  // outside the 0.52 m stop distance. The camera says 0.50 m, within 0.30 m of the route's 0.70 m.
  auto evidence = zone(Coverage::Occupied);
  evidence.stop_line_m = 0.50;
  evidence.stop_line_stamp_ns = kNow;
  EXPECT_NE(crosswalk().propose(at(0.30), evidence).hold, HoldDirective::Wait);
  YieldHandler with_camera(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16,
    0.30, 350'000'000, 0.0, false, StopTargetLimits{0.30, 0.15, true});
  EXPECT_EQ(with_camera.propose(at(0.30), evidence).hold, HoldDirective::Wait);
}
```

Red:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T5-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission stop_target_test 'RouteCameraLine.*' \
  uamc_mission yield_handler_test 'YieldHandler.WithTheSwitchOn*'
```

### Edit

1. The two fields, the switch and `route_camera_line` as above.
2. `yield_handler.cpp` and `signal_handler.cpp`: replace `std::nullopt` in
   `decide_stop_target(std::nullopt, line_, input, limits_)` with
   `route_camera_line(evidence, input, limits_, evidence_timeout_ns_)` (use
   the signal handler's own timeout member name).
3. `practice_mission.cpp`, inside `if (route_rules)`:

   ```cpp
   // S-22: off until the stop-bar answer (D10) and a course-bar producer; no launch sets it.
   stop_target_limits_.route_camera_lines = declare_parameter("route_camera_stop_lines", false);
   ```

   When it is true, subscribe to `/perception/course_features` (the type and
   QoS the Basic session uses) into a `Sample`, and in `drive_route` fill
   `evidence.stop_line_m` and `evidence.stop_line_stamp_ns` from the newest
   one that is `valid`, `stop_line_observed` and in `base_link`. When it is
   false, create no subscription.
4. `uamc_mission/README.md`, route tasks: "Camera stop lines (S-22): wired
   through `route_camera_line`; off (`route_camera_stop_lines` false) until
   the stop-bar answer (D10) and a perception producer for the course bars."

### Check

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-T5-green.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
```

Then the compare step with `T5`. Pass: all pass apart from the known red and
known flakes, and `total 22 same 22`.

Commit:

```
mission: the camera stop-line distance on routes, wired and off (B8b T5, S-22)

Route evidence can carry the camera's stop-line distance, and the yield
and signal handlers pass it to decide_stop_target through
route_camera_line when the route_camera_stop_lines switch is on. No
launch turns it on: it waits for the stop-bar answer (D10) and a
perception producer for the course bars. Basic is untouched.

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## T6. Interface and decisions

Status: `[x]`

Kind: **docs**.

Files:
- `docs/design/interface-control.md`

Edit: IF-STATE (or the `RouteProgress` section): `d` and `psi` come from the
start, a line-like snap or, for a task that declares the lane, the lane
camera on lane spans; the matcher refuses a route whose longest landmark gap
exceeds `dead_reckoning_after_m`. IF-OBSERVATIONS: route handlers may use the
camera stop-line distance only with `route_camera_stop_lines`, off pending
D10.

Check: `git diff --check`. Commit:

```
docs: lane-corrected route estimate, landmark-gap check and camera stop lines (B8b T6)

Co-Authored-By: Claude Sonnet 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- **S-21 covers a snap while this handler holds.** If another handler holds
  the car (a red light just past a crosswalk) while the crosswalk handler
  says go, a forward snap past the crosswalk line still commits its entry.
  The car stays held by the other handler; the crosswalk is then not checked
  again.
- **S-8 uses the newest odometry for the lane's stamp.** At 20 Hz and about
  16 ms old, at cruise, that is under 5 mm. Latency is not replayed from the
  odometry history as snaps are.
- **S-8 on curves.** Spans B and C have gentle curves where the straight fit
  over 0.8 m reads a small offset; the 0.15 m and 0.35 rad bounds keep a bad
  fit out, but a small bias on a curve is possible.
- **S-22** has no producer on route sessions. Turning the switch on changes
  nothing until one exists.
- **S-23** checks landmark passes, not sightings. A landmark that the camera
  misses on the day still leaves a longer gap; the in-run fault covers it.

## After merge (coordinator)

On one incremental install `$I` of the merged `increment-3`, one at a time,
on domain 50:

1. **Rescore** the 22 B1 recordings (a copy of `$EVID/rescore.sh` with `src`
   on the merged checkout) against `$EVID/before`. Pass: 22 same.
2. **Sim cases:**

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-localize.log \
     ./scripts/test-sim.sh localize --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-intermediate.log \
     ./scripts/test-sim.sh intermediate --cases nominal,lane_dropout,crosswalk --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-intermediate-odom.log \
     ./scripts/test-sim.sh intermediate --cases nominal --odom-error car_like --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-roundabout.log \
     ./scripts/test-sim.sh roundabout --cases empty,wait --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-signal.log \
     ./scripts/test-sim.sh signal --cases green,red_green --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B8b-sim-quick.log \
     ./scripts/test-sim.sh quick --install-base "$I" --domain 50
   ```

   | Case | Exercises | Expected verdict |
   | --- | --- | --- |
   | `localize` | T2's start check on the localize route; T4 if its task declares the lane | Pass, as before. |
   | `intermediate nominal`, `lane_dropout`, `crosswalk` | T1 at the crosswalk and ring holds; T4 on spans B and C | Pass, as B8a. `RouteProgress.d_valid` is true on most of spans B and C. |
   | `intermediate nominal --odom-error car_like` | T4 with odometry error: the lane holds `map -> odom` sideways | Pass. Compare the truth lateral error at the three lane-to-course handoffs with B8a's run; it should not be larger. |
   | `roundabout empty`, `wait` | T1 on the ring yield line | Pass, as B8a. |
   | `signal green`, `red_green` | T5 off; T1 on the route crosswalk | Pass, as B8a. |
   | `quick` | Qualification and Basic unchanged | Pass, unchanged. |

   Expected verdict changes: none. A case that fails: run it alone once,
   then report. If a sim session fails at launch with "has no landmark", T2
   refused a route: report the message.

## Close

The implementer ticks each ticket and records here:
- its commit ID;
- its red and green log names;
- its rescore result.

Then it reports to the coordinator. The coordinator runs the after-merge
checks, appends the B8 record to the post-T12 plan (with the two open
decisions above), and moves the S-8, S-21, S-22 (wired, off) and S-23 rows.

### Record (implementer, 2026-12-14)

Worktree `/home/sreer/projects/uamc-b8b`, branch `b8b-route-estimate`. Logs in
`~/.local/state/uamc/runs/*B8b*`; evidence in
`~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B8b/`. Every
ticket: tests red first, then green, the `--packages-above` gate (only the
known `route_reference_config_test` red; no flakes hit), and a rescore of
`total 22 same 22`. The T0 baseline equals B8a's `after-merged`.

| Ticket | Commit | Red log | Green logs | Rescore |
| --- | --- | --- | --- | --- |
| T1 | `6e626d8` | `0254-B8b-T1-red`, `0255-B8b-T1-red2` | `0254-B8b-T1-green`, `0255-B8b-T1-gate` | 22 same |
| T2 | `d751654` | `0301-B8b-T2-red` | `0301-B8b-T2-green1`, T2-gate | 22 same |
| T3 | `3b9a4c1` | `0307-B8b-T3-red` | `0307-B8b-T3-green`, T3-gate | 22 same |
| T4 | `71a3454` | `0313-B8b-T4-red`, `0314-B8b-T4-red-py` | `0314-B8b-T4-green1`, `0315-B8b-T4-green2-py`, T4-gate | 22 same |
| T5 | `6a33494` | `0320-B8b-T5-red` | `0321-B8b-T5-green1`, T5-gate | 22 same |
| T6 | `ff0adc4` | none (docs) | `git diff --check` | not needed |

Deviations (test data only; no behaviour beyond the tickets):
- T1: the plan's second test started with a `Clear` zone at the stop line,
  which releases the full-stop handler at once (hold already started, fresh
  clear view). The first call uses `Occupied` so the car is held before the
  snap. Both new tests were red without the edit.
- T4: `test_course_task_setup.py` has no `launched` helper; the test uses the
  file's `assemble` and makes the per-task `tmp_path` subdirectory. The Rig
  in `test_course_matcher_node.cpp` gained an optional `task` argument and a
  `see_lane` helper for the optional driving test, which is included
  (`TheLaneOnASpanSetsTheSidewaysOffsetOnTheRouteProgress`).
- T2: measured gap bounds are 8.22 to 17.68 m as planned. The localization
  README already said the intermediate launch sets 13 m for a "12.2 m"
  stretch; left unchanged (not part of the ticket).

Unverified: sim cases (coordinator, After merge); T5's `practice_mission`
subscription is not exercised by a test (switch off everywhere).
