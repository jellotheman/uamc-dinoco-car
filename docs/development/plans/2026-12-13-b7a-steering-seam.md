# B7a one steering choice and the maneuver seam plan

2026-12-13. Task plan for the first half of step **B7** (group **G6**) of the
[post-T12 task-architecture plan](2026-12-13-post-t12-task-architecture.md),
based on `increment-3` at `9a02832`. Branch `b7-steering-seam-costmap`,
worktree `/home/sreer/projects/uamc-b7`. The second half (group GC: the
costmap, S-16, S-29 and S-37) is
[B7b](2026-12-13-b7b-costmap.md). It starts after this half is merged.

Sources:
- review [D-6 and §7.3 item 2](../reviews/2026-12-13-increment-03-task-architecture.md);
- [analysis D-6](../reviews/2026-12-13-architecture-review-analysis.md);
- the post-T12 plan's answer to **Q-4** ("seam now with GC; bypass and parking
  hand one path type to one tracking call; overtake is the later third
  adapter") and the **AR3** done-check ("Bypass and parking use the same
  reference interface. Tests preserve holds, single path ownership,
  missing-reference behavior and the standstill-to-reverse gate").

This work is sim only: nothing here is car evidence. Gazebo is not run here.
The coordinator runs the sim cases named under
[After merge](#after-merge-coordinator).

**Why B7 is split.** B7 is size L: eight code tickets across mission,
tracking, bringup, sim and the scorer. B7a (two tickets, mission only) is a
reviewable checkpoint with its own sim cases. Its steering change alters every
route hold. That should be judged on its own sims before the costmap changes
the bypass.

**For the implementer.** Every choice is settled here. Do the tickets in
order and copy the names, values, code and commands as written. Where the plan
says "stop and report", do exactly that: do not work around it.

## Problem

**D-6: two steering choices.** In a route task the arbiter picks a steering:
the hold owner's, else the path owner's, else the lane's
(`arbiter.cpp:98-103`). The hold engine (`TaskPolicy::step`) freezes it when a
hold begins and returns it as `TaskDecision.hold_steering_rad`.
`PracticeMission::drive_route` ignores both:

```cpp
// The bypass owns the path while it departs and returns: its steering, not the route's.
if (tick.arbiter.path_owner == uamc::task::handler_kind::Bypass && evidence.bypass_steering_rad) {
  steering = evidence.bypass_steering_rad;
}
...
publish_command(time, decision, steering.value_or(0.0), backward);
```

So a route hold (a red light, a crosswalk, the ring, the bypass wait, the
parking stops) publishes the live tracker steering, not the frozen one. Basic
and Qualification already publish `decision.hold_steering_rad.value_or(...)`.

**Review §7.3 item 2.** Two points:
- `drive_route` turns a missing steering into a hold, using the route
  tracker's optional. Once the published steering is the arbiter's, the check
  must test the steering actually used.
- Freezing the steering during a hold changes every route task's hold, so the
  check must include signal and roundabout.

**A dead reason, found while planning.**

```cpp
if (!steering && decision.state == TaskState::Travel) { decision.state = TaskState::Hold; ... }
state_.reason = steering || decision.state != TaskState::Travel ? tick.arbiter.narrative.reason
  : "Cannot track course: " + track_reason;
```

The reason line tests the state after it was forced to Hold, so
"Cannot track course: ..." is never shown. T1 fixes that as part of the one
check.

**Q-4: two tracking paths.**
- Parking reverses on `parking_reference()`. That builds a `ReferencePath`
  from `ParkingHandler::reverse_reference()` and calls `track_path`.
- The route bypass reaches tracking through `RouteObstruction`'s steering
  callback, `route_bypass_steering()`. That converts the bypass tracking points
  and calls `track_reference`.

They are two shapes and two calls for one job.

## Decision

These choices are settled.

**One steering choice (T1).** A pure function decides the steering a route
task publishes:

1. a hold, finish or fault in force: the steering the hold engine froze when
   it began (`decision.hold_steering_rad`);
2. travel with a maneuver that owns the path and gives a steering (the
   bypass): that steering;
3. otherwise travel: the lane value, which is the route tracker's steering,
   or the parking tracker's while parking reverses or corrects;
4. nothing usable in travel: none, and the caller holds with
   "Cannot track course: <reason>".

The arbiter is not changed: Basic and Qualification also use it. The
function reads the path owner's own proposal from `ArbiterResult.proposals`.

**One maneuver path (T2).** `ManeuverPath` is the one type a maneuver hands to
tracking. It holds body-frame points from the rear axle at a stamp, for a
forward tracker:
- A reverse maneuver hands its path mirrored in x (`parking_plan.hpp`), and
  the arbiter's `reverse` flag makes the car back up.
- Its two adapters today are parking and the route bypass. The Finale's
  overtake will be the third.

`PracticeMission::track_maneuver` is the one tracking call. It adapts the path
for the tracker's frame (`ReferenceAdapter`) and tracks it. Every rule stays in
the handlers, unchanged:
- **Holds:** the handlers propose them and the hold engine freezes them (T1).
- **Single path ownership:** the arbiter refuses two owners.
- **Missing reference:** the bypass handler faults "Required bypass tracking
  evidence lost". Parking travel holds with "Cannot track course: no bay path
  ahead" (shown since T1).
- **Standstill-to-reverse gate:** parking plans only after a measured
  standstill, and `reverse_reference` is empty before that, so no path is
  handed.

T2 is neutral. Parking's tracker is pure pursuit (body frame), whose adapter
copies the points as they are. The bypass keeps its tracker, adapter and
one-tick bridge (`bypass_hold_`).

**Basic is untouched.** Basic's own bypass steering
(`practice_mission.cpp:285-291`) and `publish_basic`/Qualification are not
edited.

## Rules

- **Kind.** T1 is a behaviour change on every route task: holds publish the
  frozen steering. T2 is neutral.
- **Stop and report** on any of these:
  - any rescore `DIFF`;
  - a change to Qualification or Basic code paths (`publish_basic`, the
    Qualification publish, `basic_course.cpp`, `basic_handlers.cpp`,
    `arbiter.cpp`);
  - a change to `basic_events.py`, `practice_events.py`, `score_basic`,
    `score_practice` or an archived `.msg`;
  - any speed change.
- **One commit per ticket**, T1 then T2, with exactly the files listed.
  Fallback: `git revert <commit>`. The step's fallback is to revert both. The
  stage C steering and scan test stay as they are today.
- **Red first.** Write the ticket's tests, run them, and see the new ones
  fail. A missing header is a compile error, and that counts as red. Identity
  tests pass both before and after the edit.
- **Runs.**
  - Every run goes through `./scripts/run-logged.sh` into
    `~/.local/state/uamc/runs/HHMM-B7a-<what>.log`.
  - Run one background task per run, with no watcher or polling loops.
  - Never run Gazebo.
  - Builds use `UAMC_BUILD_JOBS=2`, and gates use `--ctest-jobs 2`.
- **Known red:** `route_reference_config_test`.
- **Known flakes:** record these; do not chase them. Run a failing test alone
  once before calling it real.
  - `ekf_synthetic_test` under load;
  - `test_terminal_continuity` and `mission_authority_contract_test` in the
    parallel pass;
  - Basic `stale` and `prohibited` receipt timing, the authority join blip,
    and the recorder missing the perception topics. These three are sim-only.
- Skills: `tdd`, `codebase-design`. No new library API is used, so Context7
  is not needed.
- `EVID=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B7a`.

## T0. Install, helper scripts and the identity baseline (no commit)

Status: `[x]` Done (no commit). Install `/home/sreer/.cache/uamc-ros-ws/9f6b044c106d/install`; logs `1744-B7a-T0-build.log`, `1751-B7a-rescore-before.log`; total 22, no DIFF against the B6 merged outputs.

1. Build this worktree's incremental install before any edit:

   ```bash
   cd /home/sreer/projects/uamc-b7
   UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T0-build.log \
     ./scripts/test-ros.sh --incremental --build-only
   ```

   Set `WS` to the path on the log's `Incremental output:` line, and
   `INSTALL=$WS/install`.

2. Copy the B6 helper scripts with their worktree path changed:

   ```bash
   mkdir -p $EVID
   B6=~/.local/state/uamc/rewrite-delivery/increment-03-evidence/B6
   for f in rescore.sh mission-test.sh scorer-pytest.sh compare.sh; do
     sed 's#/home/sreer/projects/uamc-b6#/home/sreer/projects/uamc-b7#g' $B6/$f > $EVID/$f
   done
   grep -n 'uamc-b' $EVID/*.sh
   ```

   Every line printed must name `uamc-b7`; none may name `uamc-b6`.
   `compare.sh EVID INSTALL T` rescores into `EVID/after-T` and compares with
   `EVID/before`.

3. Score the baseline and compare it with the B6 merged outputs:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-rescore-before.log \
     bash $EVID/rescore.sh "$INSTALL" $EVID/before
   for f in $B6/after-merged/*.json; do
     cmp "$f" $EVID/before/$(basename "$f") || echo "DIFF $(basename "$f")"; done
   ```

   Pass: `total 22`, and no `DIFF`. The baseline is `$EVID/before`.

The **compare step**, used by T2 (`<T>` is the ticket):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-<T>-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" <T>
```

Pass: `total 22 same 22`.

## T1. One steering choice for route tasks (D-6)

Status: `[x]` Commit `f9c07ca`. Red `*-B7a-T1-red.log` (no `route_steering.hpp`); green `*-B7a-T1-green.log` (route_steering 7, task_policy 5, task_runner 9, arbiter 18 pass).

Kind: **behaviour**. Every route hold now publishes the steering frozen when
it began. Travel steering is unchanged.

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/route_steering.hpp` (new)
- `ros2_ws/src/uamc_mission/src/route_steering.cpp` (new)
- `ros2_ws/src/uamc_mission/test/test_route_steering.cpp` (new)
- `ros2_ws/src/uamc_mission/CMakeLists.txt`
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_mission/README.md`

### Tests first

`test/test_route_steering.cpp`:

```cpp
#include <gtest/gtest.h>

#include <optional>

#include "uamc_mission/route_steering.hpp"

namespace uamc
{
namespace
{
TaskDecision travel()
{
  return {TaskState::Travel, 0.16, std::nullopt, false, std::nullopt};
}

TaskDecision stopped(TaskState state, double frozen)
{
  return {state, 0.0, frozen, false, std::nullopt};
}

// No maneuver owns the path: a constraint handler only.
ArbiterResult lane()
{
  ArbiterResult result;
  Proposal crosswalk;
  crosswalk.handler = "crosswalk";
  result.proposals.push_back(crosswalk);
  return result;
}

ArbiterResult owned_by(const char * handler, std::optional<double> steering)
{
  ArbiterResult result;
  Proposal owner;
  owner.handler = handler;
  owner.kind = HandlerKind::Maneuver;
  owner.owns_path = true;
  owner.steering_rad = steering;
  result.proposals.push_back(owner);
  result.path_owner = handler;
  result.steering_rad = steering.value_or(0.05);
  return result;
}

double value(std::optional<double> steering)
{
  EXPECT_TRUE(steering.has_value());
  return steering.value_or(-99.0);
}
}  // namespace

// D-6: the route path published the live lane or bypass steering during a hold.
TEST(RouteSteering, AHoldPublishesTheSteeringFrozenWhenItBeganNotTheLiveOne)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Hold, 0.20), lane(), 0.05)), 0.20);
  EXPECT_DOUBLE_EQ(
    value(route_steering(stopped(TaskState::Hold, 0.20), owned_by("bypass", -0.10), 0.05)), 0.20);
}

TEST(RouteSteering, AFinishOrAFaultAlsoPublishesTheFrozenSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Finish, 0.12), lane(), 0.05)), 0.12);
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Fault, -0.07), lane(), 0.05)), -0.07);
}

TEST(RouteSteering, AHoldNeedsNoLiveSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(stopped(TaskState::Hold, 0.20), lane(), std::nullopt)), 0.20);
}

TEST(RouteSteering, TravelOnTheLanePublishesTheLaneSteering)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), lane(), 0.05)), 0.05);
}

TEST(RouteSteering, TravelWithAManeuverOwningThePathPublishesItsSteeringEvenWithoutALane)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("bypass", -0.10), 0.05)), -0.10);
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("bypass", -0.10), std::nullopt)), -0.10);
}

// Parking reverses on its own tracker's steering, which the caller passes as the lane value.
TEST(RouteSteering, AnOwnerWithoutItsOwnSteeringIsSteeredByTheLaneValue)
{
  EXPECT_DOUBLE_EQ(value(route_steering(travel(), owned_by("parking", std::nullopt), 0.30)), 0.30);
}

// Review 7.3 item 2: the no-steering hold tests the steering actually used.
TEST(RouteSteering, NoUsableSteeringInTravelIsNone)
{
  EXPECT_FALSE(route_steering(travel(), lane(), std::nullopt));
  EXPECT_FALSE(route_steering(travel(), owned_by("parking", std::nullopt), std::nullopt));
}
}  // namespace uamc
```

`CMakeLists.txt`:
- add `src/route_steering.cpp` to `practice_driving`, in alphabetical order
  after `src/route_driver.cpp`;
- add this test beside `route_driver_test`:

```cmake
  ament_add_gtest(route_steering_test test/test_route_steering.cpp)
  target_link_libraries(route_steering_test practice_driving)
```

Red (compile error: no `route_steering.hpp`):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T1-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission route_steering_test 'RouteSteering.*'
```

### Edit

`include/uamc_mission/route_steering.hpp`:

```cpp
#ifndef UAMC_MISSION__ROUTE_STEERING_HPP_
#define UAMC_MISSION__ROUTE_STEERING_HPP_

#include <optional>

#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/task_policy.hpp"

namespace uamc
{
// The steering a route task publishes this tick: the one choice (D-6), made from the hold engine's
// decision and the arbiter's result.
//   * A hold, finish or fault in force: the steering the hold engine froze when it began.
//   * Travel with a maneuver that owns the path and gives a steering (the route bypass): that steering.
//   * Otherwise travel: `lane_steering_rad`, the route tracker's steering (the parking tracker's while
//     the parking maneuver reverses or corrects).
// Empty only in travel with nothing usable: the caller then holds ("Cannot track course").
std::optional<double> route_steering(
  const TaskDecision & decision, const ArbiterResult & arbiter,
  std::optional<double> lane_steering_rad);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_STEERING_HPP_
```

`src/route_steering.cpp`:

```cpp
#include "uamc_mission/route_steering.hpp"

namespace uamc
{
std::optional<double> route_steering(
  const TaskDecision & decision, const ArbiterResult & arbiter,
  std::optional<double> lane_steering_rad)
{
  if (decision.state != TaskState::Travel) {
    // The hold engine sets it for every state but travel (TaskPolicy::step).
    return decision.hold_steering_rad;
  }
  if (!arbiter.path_owner.empty()) {
    for (const auto & proposal : arbiter.proposals) {
      if (proposal.handler == arbiter.path_owner && proposal.owns_path && proposal.steering_rad) {
        return proposal.steering_rad;
      }
    }
  }
  return lane_steering_rad;
}
}  // namespace uamc
```

`src/practice_mission.cpp`:
1. Add `#include "uamc_mission/route_steering.hpp"` with the other
   `uamc_mission/` includes.
2. In `drive_route`, replace everything from the line after the
   `route_runner_->tick(...)` call down to and including the
   `publish_command(...)` line:

   ```cpp
   // The bypass owns the path while it departs and returns: its steering, not the route's.
   if (tick.arbiter.path_owner == uamc::task::handler_kind::Bypass && evidence.bypass_steering_rad) {
     steering = evidence.bypass_steering_rad;
   }
   auto decision = tick.outcome;
   if (!steering && decision.state == TaskState::Travel) {
     decision.state = TaskState::Hold;
     decision.speed_mps = 0.0;
   }
   state_.phase = tick.arbiter.narrative.activity;
   state_.reason = steering || decision.state != TaskState::Travel ?
     tick.arbiter.narrative.reason : "Cannot track course: " + track_reason;
   if (cursor) {state_.progress_m = std::max(state_.progress_m, cursor->route_s_m);}
   // The maneuver's travel is backward; its odometry progress (distance driven) keeps growing.
   const bool backward = tick.arbiter.reverse && decision.state == TaskState::Travel;
   publish_command(time, decision, steering.value_or(0.0), backward);
   ```

   with:

   ```cpp
   auto decision = tick.outcome;
   // One steering choice (D-6): the hold's frozen steering, else the path owner's, else the lane's.
   const auto published = route_steering(decision, tick.arbiter, steering);
   // No usable steering for travel: hold, and say why (tested before the state is changed).
   const bool untracked = !published && decision.state == TaskState::Travel;
   if (untracked) {
     decision.state = TaskState::Hold;
     decision.speed_mps = 0.0;
   }
   state_.phase = tick.arbiter.narrative.activity;
   state_.reason = untracked ? "Cannot track course: " + track_reason : tick.arbiter.narrative.reason;
   if (cursor) {state_.progress_m = std::max(state_.progress_m, cursor->route_s_m);}
   // The maneuver's travel is backward; its odometry progress (distance driven) keeps growing.
   const bool backward = tick.arbiter.reverse && decision.state == TaskState::Travel;
   publish_command(time, decision, published.value_or(0.0), backward);
   ```

   `tick(...)` still gets `steering.value_or(0.0)` as its lane steering. That
   is the value the hold engine freezes when a hold begins on the lane.
   `handler_kind::Bypass` may no longer be used in this function. Leave the
   `uamc_task` include alone if other code uses it.
3. Do not touch `publish_basic`, the Qualification publish or
   `route_bypass_steering`.

`README.md` (uamc_mission): in the section that describes route-task driving
(search for `drive_route` or "route task"), add one paragraph:

> **Steering (B7a, D-6).** A route task publishes one steering choice
> (`route_steering.hpp`). While a hold, finish or fault is in force, it
> publishes the steering frozen when the hold began. In travel it publishes
> the path owner's steering (the bypass), else the lane tracker's (the parking
> tracker's while parking reverses). With none usable in travel the car holds
> with "Cannot track course: <reason>".

If the README has no such section, add the paragraph after the package's
first description of the route task.

### Check

Green:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T1-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission route_steering_test 'RouteSteering.*' \
  uamc_mission task_policy_test '*' uamc_mission task_runner_test '*' uamc_mission arbiter_test '*'
```

Pass: every test passes. The package gate runs once, after T2.

Commit with exactly the six files:

```
mission: one steering choice for route tasks (D-6)

Route tasks publish the steering the hold engine froze while a hold,
finish or fault is in force, the path owner's steering in travel, else
the lane tracker's. No usable steering in travel holds, and the reason
"Cannot track course" is now shown (it tested the state after the hold
was forced).

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
```

Use `git add <the six paths>` and check `git diff --cached --stat` before
committing. The same applies to T2.

## T2. The maneuver seam: one path type and one tracking call (Q-4, AR3)

Status: `[x]` Commit `230a9c1`. Red `*-B7a-T2-red2.log` (no `maneuver_path.hpp`; `T2-red.log` was a malformed test file); green `*-B7a-T2-green.log` (maneuver_path 3, parking_handler 23, arbiter 18, route_bypass 25, task_policy 5, route_steering 7); gate `*-B7a-T2-gate.log` (1571 tests, only the known `route_reference_config_test` red, retried serially); rescore `*-B7a-T2-rescore.log`: total 22 same 22.

Kind: **neutral**. Parking and the route bypass give the same steering as
before. Identity: the rescore, and the parking, arbiter and route bypass
tests unchanged.

Files:
- `ros2_ws/src/uamc_mission/include/uamc_mission/maneuver_path.hpp` (new)
- `ros2_ws/src/uamc_mission/src/maneuver_path.cpp` (new)
- `ros2_ws/src/uamc_mission/test/test_maneuver_path.cpp` (new)
- `ros2_ws/src/uamc_mission/CMakeLists.txt`
- `ros2_ws/src/uamc_mission/src/practice_mission.cpp`
- `ros2_ws/src/uamc_mission/README.md`

### Interface

`include/uamc_mission/maneuver_path.hpp`:

```cpp
#ifndef UAMC_MISSION__MANEUVER_PATH_HPP_
#define UAMC_MISSION__MANEUVER_PATH_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include "uamc_mission/bypass.hpp"
#include "uamc_mission/parking_handler.hpp"
#include "uamc_mission/reference_adapter.hpp"

namespace uamc
{
// The one path a maneuver hands to tracking (Q-4, AR3). The route bypass and the parking maneuver are
// its adapters today; the Finale's overtake will be the third. Points are in the car's frame from the
// rear axle at `stamp_ns`, for a forward tracker: a reverse maneuver hands its path mirrored in x
// (parking_plan.hpp), and the arbiter's `reverse` flag, not the path, makes the car back up.
//
// The rules stay with the maneuver's handler: it alone owns the path (the arbiter refuses two
// owners), it proposes the holds (the hold engine freezes their steering), parking plans only after
// a measured standstill (no path before), and a maneuver with no path hands none, so its caller holds
// with the reason.
struct ManeuverPath
{
  std::vector<BodyPoint> points;
  std::int64_t stamp_ns{0};
};

// Parking: the mirrored reverse path, padded by `pad_m`, while the handler reverses or corrects;
// none before the standstill gate has let it plan, after it, or with fewer than two points.
std::optional<ManeuverPath> maneuver_path(
  const ParkingHandler & parking, const AxlePose & car, double pad_m, std::int64_t now_ns);

// The route bypass: its tracking points (BypassReference::tracking_points), as they are.
ManeuverPath maneuver_path(const std::vector<BypassTrackingPoint> & points, std::int64_t stamp_ns);
}  // namespace uamc

#endif  // UAMC_MISSION__MANEUVER_PATH_HPP_
```

### Tests first

`test/test_maneuver_path.cpp`:
1. Start with the same includes as `test/test_parking_handler.cpp`, plus
   `#include "uamc_mission/maneuver_path.hpp"` and `#include <vector>`.
2. Copy its lines 12 to 86 verbatim: `namespace uamc {`, the anonymous
   namespace with its helpers, and that namespace's closing
   `}  // namespace`. The helpers are `config()`, `route()`, `at()`,
   `bay()`, `on_road()`, `stopped()` and `planned()`, with `kPi`, `kNow`,
   `kTimeout` and `kBay`.
3. Then add:

```cpp
TEST(ManeuverPath, ParkingHandsNoPathBeforeTheStandstillGateLetsItPlan)
{
  ParkingHandler handler(route(), config());
  handler.propose(at(0.2), bay(Coverage::Clear));
  handler.propose(at(1.93), stopped(on_road(0.75)));
  ASSERT_EQ(handler.phase(), ParkingPhase::Positioning);
  EXPECT_FALSE(maneuver_path(handler, on_road(0.75), 0.25, kNow));
}

TEST(ManeuverPath, ParkingHandsItsMirroredReversePathOnceItReverses)
{
  auto handler = planned();
  ASSERT_EQ(handler.phase(), ParkingPhase::Reversing);
  const auto reference = handler.reverse_reference(on_road(0.75), 0.25);
  const auto path = maneuver_path(handler, on_road(0.75), 0.25, kNow);
  ASSERT_TRUE(reference && path);
  EXPECT_EQ(path->stamp_ns, kNow);
  ASSERT_EQ(path->points.size(), reference->points.size());
  for (std::size_t i = 0; i < path->points.size(); ++i) {
    EXPECT_DOUBLE_EQ(path->points[i].x, reference->points[i].x);
    EXPECT_DOUBLE_EQ(path->points[i].y, reference->points[i].y);
  }
}

TEST(ManeuverPath, TheBypassHandsItsTrackingPointsAsTheyAre)
{
  const std::vector<BypassTrackingPoint> points{{0.1, 0.0}, {0.2, -0.01}, {0.3, -0.03}};
  const auto path = maneuver_path(points, kNow);
  EXPECT_EQ(path.stamp_ns, kNow);
  ASSERT_EQ(path.points.size(), 3u);
  for (std::size_t i = 0; i < 3; ++i) {
    EXPECT_DOUBLE_EQ(path.points[i].x, points[i].x);
    EXPECT_DOUBLE_EQ(path.points[i].y, points[i].y);
  }
}
}  // namespace uamc
```

The tests follow the copied `}  // namespace` (the anonymous one), inside
`namespace uamc`, which the last line closes.

`CMakeLists.txt`:
- add `src/maneuver_path.cpp` to `practice_driving`, after `src/bypass.cpp`;
- add beside `parking_handler_test`:

```cmake
  ament_add_gtest(maneuver_path_test test/test_maneuver_path.cpp)
  target_link_libraries(maneuver_path_test practice_driving)
```

Red (compile error: no `maneuver_path.hpp`):

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T2-red.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission maneuver_path_test 'ManeuverPath.*'
```

### Edit

`src/maneuver_path.cpp`:

```cpp
#include "uamc_mission/maneuver_path.hpp"

namespace uamc
{
std::optional<ManeuverPath> maneuver_path(
  const ParkingHandler & parking, const AxlePose & car, double pad_m, std::int64_t now_ns)
{
  const auto reference = parking.reverse_reference(car, pad_m);
  if (!reference || reference->points.size() < 2) {
    return std::nullopt;
  }
  return ManeuverPath{reference->points, now_ns};
}

ManeuverPath maneuver_path(const std::vector<BypassTrackingPoint> & points, std::int64_t stamp_ns)
{
  ManeuverPath path;
  path.stamp_ns = stamp_ns;
  path.points.reserve(points.size());
  for (const auto & point : points) {
    path.points.push_back({point.x, point.y});
  }
  return path;
}
}  // namespace uamc
```

`src/practice_mission.cpp`:
1. Add `#include "uamc_mission/maneuver_path.hpp"`.
2. Add a member beside `parking_tracker_`:
   `std::optional<ReferenceAdapter> parking_adapter_;`. Delete the
   `parking_path_id_` member.
3. In `setup_parking()`, after `parking_tracker_ = load_tracker(...)`, add:

   ```cpp
   // Its paths reach it through the one maneuver tracking call (`track_maneuver`).
   parking_adapter_.emplace(parking_tracker_->reference_frame(), timeout_,
     [this](std::int64_t stamp_ns) {return odom_from_body(stamp_ns);});
   ```

4. Add this method beside `track_reference`:

   ```cpp
   // The one tracking call of every maneuver (Q-4): the maneuver's path, adapted for `tracker`'s
   // frame and tracked. No path is NoReference with `missing` as the reason.
   TrackResult track_maneuver(
     Tracker & tracker, ReferenceAdapter & adapter, const std::optional<ManeuverPath> & path,
     const char * missing, std::int64_t now_ns)
   {
     if (!path) {
       return {std::nullopt, CannotTrack{TrackFailure::NoReference, missing}};
     }
     return track_reference(tracker, adapter, path->points, path->stamp_ns, now_ns);
   }
   ```

5. Delete `parking_reference()` and its comment. In `drive_route`, replace

   ```cpp
   const auto tracked = parking_reference(*parking, *car, now_ns);
   ```

   with

   ```cpp
   const auto tracked = track_maneuver(*parking_tracker_, *parking_adapter_,
     maneuver_path(*parking, *car, parking_lookahead_m_, now_ns), "no bay path ahead", now_ns);
   ```

6. In `route_bypass_steering()` (the route bypass, not Basic's lambda near
   line 285), replace the `body` vector and its loop, and the
   `track_reference(...)` call, with:

   ```cpp
   const auto tracked = track_maneuver(*bypass_tracker_, *bypass_adapter_,
     maneuver_path(points, now_ns), "no bypass path", now_ns);
   ```

   Keep the rest of the function (the `bypass_hold_` bridge) as it is.
7. Update the comment above `setup_parking()` that points to
   `parking_reference`. It should now point to `maneuver_path.hpp`.

If `odom_from_body` is not callable at that point in `setup_parking()`, or
`timeout_` is not yet set, stop and report.

`README.md` (uamc_mission): after the T1 paragraph, add:

> **Maneuver seam (B7a, Q-4).** Parking and the route bypass hand tracking
> one type, `ManeuverPath` (`maneuver_path.hpp`). That type is body-frame
> points from the rear axle, for a forward tracker; a reverse maneuver hands
> its path mirrored. Both are tracked by one call, `track_maneuver`. The
> handlers keep the rules: one path owner, their holds, no parking path before
> the measured standstill, and a hold or fault with a reason when a maneuver
> has no path. The Finale's overtake is the third adapter.

### Check

Green, with the identity tests for the four AR3 properties:

```bash
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T2-green.log \
  bash $EVID/mission-test.sh "$WS" uamc_mission maneuver_path_test 'ManeuverPath.*' \
  uamc_mission parking_handler_test '*' uamc_mission arbiter_test '*' \
  uamc_mission route_bypass_test '*' uamc_mission task_policy_test '*' \
  uamc_mission route_steering_test '*'
```

What these cover:
- **Holds:** `task_policy_test` and `route_steering_test`.
- **Single path ownership:**
  `Arbiter.TwoManeuversClaimingThePathAreRejectedAsAFault`.
- **Missing reference:**
  `RouteBypassHandler.DrivesTheBypassThenVerifiesItIsBackOnTheRoute` (a lost
  bypass steering faults), and
  `ParkingHandler.ACarThatCannotBePlannedFromFaultsWithAReason`.
- **Standstill-to-reverse gate:**
  `ParkingHandler.StopsAtTheManeuverStartAndWaitsForAMeasuredStandstill` and
  `ManeuverPath.ParkingHandsNoPathBeforeTheStandstillGateLetsItPlan`.

Then the package gate and the rescore:

```bash
UAMC_BUILD_JOBS=2 ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T2-gate.log \
  ./scripts/test-ros.sh --incremental --packages-above uamc_mission --ctest-jobs 2
./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-T2-rescore.log \
  bash $EVID/compare.sh $EVID "$INSTALL" T2
```

Pass: the gate passes apart from the known red and known flakes, and
`total 22 same 22`.

Commit with exactly the six files:

```
mission: one maneuver path and one tracking call for bypass and parking (Q-4)

Parking and the route bypass hand tracking one ManeuverPath (body-frame
points from the rear axle, for a forward tracker) and are tracked by
one call, track_maneuver. The handlers keep ownership, holds, the
missing-path hold or fault and parking's standstill gate. Neutral: the
same steering as before.

Co-Authored-By: Claude Opus 5.5 <noreply@anthropic.com>
```

## Limits (record, do not fix)

- The frozen steering during a hold is whatever the lane tracker gave on the
  hold's first tick. On the bypass wait, the wheels now stay at that value
  until the departure, then turn to the bypass steering. Before, they
  pre-turned while the car stood.
- In a forced "Cannot track course" hold in travel, the command still
  carries steering 0.0, as before. That is not a hold-engine hold, so there
  is no frozen value.
- Parking Settling now publishes the steering frozen at the start of
  Settling. Before, it published the route tracker's live value from inside
  the bay.

## After merge (coordinator)

On one incremental install of the merged `increment-3`, one at a time, on
domain 50. `$I` is that install.

1. **Rescore** the 22 B1 recordings: a copy of `$EVID/rescore.sh` with `src`
   pointed at the merged checkout, compared with `$EVID/before`. Pass: 22
   same.
2. **Four sim cases.** These are the plan row's G6 checks, each a case with a
   route hold, where the freeze acts:

   ```bash
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-sim-intermediate-nominal.log \
     ./scripts/test-sim.sh intermediate --cases nominal --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-sim-parking-free.log \
     ./scripts/test-sim.sh parking --cases free --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-sim-signal-red-green.log \
     ./scripts/test-sim.sh signal --cases red_green --install-base "$I" --domain 50
   ./scripts/run-logged.sh ~/.local/state/uamc/runs/$(date +%H%M)-B7a-sim-roundabout-wait.log \
     ./scripts/test-sim.sh roundabout --cases wait --install-base "$I" --domain 50
   ```

   - `intermediate nominal`: holds at the bypass wait and the parking stops,
     and the bypass's own steering in travel.
   - `parking free`: the reverse on the parking tracker through the new seam,
     and the Positioning and Settling holds.
   - `signal red_green`: a red hold that ends.
   - `roundabout wait`: a ring hold that ends.

   **Expected verdicts: unchanged** (every case passes, as at B6). Only the
   steering published while stopped changes, and the scorers judge positions,
   not standstill steering. Small numeric shifts in metrics are expected:
   hold and departure times, and the first metres after a hold, because the
   wheels start from the frozen angle. A verdict that changes is a finding.
   Run that case alone once, then report it with the case's `score.json`.
3. **No `qual` or `basic`.** Their code is not touched, and their 7 rescore
   outputs are byte-identical.

## Close

The implementer ticks each ticket and records here its commit ID, its red and
green log names, and the T2 rescore result. Then it reports to the
coordinator, who runs the after-merge checks and appends the B7a record to
the post-T12 plan. B7b starts from the merged `increment-3`.
