#include <gtest/gtest.h>

#include <stdexcept>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_mission/crosswalk_route.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
namespace
{
const std::string kData = UAMC_COURSE_DATA_DIR;

using uamc_assessment::Coverage;
constexpr std::int64_t kNow = 5'000'000'000;

// A crosswalk whose near edge is 1.0 m along the route; stop distance 0.52 m (front 0.30 m plus
// the 0.22 m stop target), so the car holds once its rear axle is within 0.67 m of the line
// (the route margin is 0.15 m).
YieldHandler crosswalk(double window_m = 0.0)
{
  return YieldHandler(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16, 0.30,
           350'000'000, window_m);
}

// A crosswalk 3.0 m along, so the hold point is at 2.33 m. A crosswalk approached out of a turn
// may be seen whole only before the hold point. On the Intermediate route that is `cw_east_road`,
// last seen whole 1.15 m before it; the window is 1.5 m.
YieldHandler windowed(double window_m)
{
  return YieldHandler(kCrosswalkYield, {uamc_course::StopRule::Yield, 3.0}, "z_cw", 0.52, 0.16, 0.30,
           350'000'000, window_m);
}

HandlerInput at(double along, std::int64_t now = kNow)
{
  return HandlerInput{now, std::nullopt, RouteCursor{0, 0.0, along, 2}, along};
}

RouteEvidence zone(Coverage state, std::int64_t stamp = kNow)
{
  RouteEvidence evidence;
  evidence.zones["z_cw"] = ZoneEvidence{state, stamp};
  return evidence;
}
}  // namespace

TEST(YieldHandler, AnOccupiedCrosswalkHoldsTheCarOutsideIt)
{
  auto handler = crosswalk();
  const auto proposal = handler.propose(at(0.35), zone(Coverage::Occupied));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.handler.c_str(), "crosswalk");
  EXPECT_STREQ(proposal.narrative.activity, "waiting_crosswalk");
  EXPECT_FALSE(handler.done());
}

TEST(YieldHandler, OnlyTheBoundZoneCounts)
{
  auto handler = crosswalk();
  RouteEvidence evidence;
  evidence.zones["z_other"] = ZoneEvidence{Coverage::Clear, kNow};
  EXPECT_EQ(handler.propose(at(0.35), evidence).hold, HoldDirective::Wait);
}

TEST(YieldHandler, AClearedCrosswalkIsCrossedWithoutStopping)
{
  auto handler = crosswalk();
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Occupied)).hold, HoldDirective::Wait);
  const auto go = handler.propose(at(0.35, kNow + 100'000'000), zone(Coverage::Clear, kNow + 100'000'000));
  EXPECT_EQ(go.hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_STREQ(go.narrative.activity, "approach_crosswalk");
  ASSERT_TRUE(go.speed_cap_mps);
  EXPECT_DOUBLE_EQ(*go.speed_cap_mps, 0.16);
}

TEST(YieldHandler, ReleasedAtTheHoldPointItCarriesOnWhenTheZoneLeavesTheCamerasView)
{
  // Close to a crosswalk the camera no longer sees the whole crossing (the zone starts at the
  // line). A car released on a fresh clear observation keeps going on a lost or partial view
  // (a crosswalk binding has a release window; the roundabout's does not, see below)...
  auto handler = crosswalk(0.5);
  ASSERT_EQ(handler.propose(at(0.40), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(0.60, kNow + 1'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(0.65, kNow + 1'500'000'000), zone(Coverage::Clear, kNow)).hold,
    HoldDirective::ReleaseWhenStopped);
  // ...but someone seen stepping onto it before the car reaches it holds the car again, and it
  // then needs a fresh clear observation to go.
  const auto seen = kNow + 1'600'000'000;
  EXPECT_EQ(handler.propose(at(0.66, seen), zone(Coverage::Occupied, seen)).hold, HoldDirective::Wait);
  EXPECT_EQ(handler.propose(at(0.66, seen + 100'000'000), zone(Coverage::Unknown, seen)).hold,
    HoldDirective::Wait);
  EXPECT_FALSE(handler.done());
}

TEST(YieldHandler, ApproachingWithoutAClearViewHoldsAtTheHoldPoint)
{
  auto handler = crosswalk();
  // Far from the line nothing is asked yet; at the hold point an unseen crossing holds.
  EXPECT_EQ(handler.propose(at(0.0), zone(Coverage::Unknown, 0)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Unknown, 0)).hold, HoldDirective::Wait);
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Clear, kNow - 400'000'000)).hold, HoldDirective::Wait);
}

TEST(YieldHandler, OnceTheFrontReachesTheCrosswalkItHandsOn)
{
  auto handler = crosswalk();
  EXPECT_EQ(handler.propose(at(0.71), zone(Coverage::Occupied)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
}

TEST(YieldHandler, ACrosswalkClearedDuringTheHoldReleasesThroughTheRunner)
{
  TaskRunner<RouteEvidence> runner("crosswalk", {"crosswalk"},
    [](std::string_view, double, std::size_t) {return std::make_unique<YieldHandler>(crosswalk());},
    0.16, 0.015, 0.45);
  auto now = kNow;
  EXPECT_EQ(runner.tick(now, RouteCursor{0, 0.0, 0.35, 2}, 0.35, zone(Coverage::Occupied, now),
    MeasuredMotion{now, 0.0}, 0.0).outcome.state, TaskState::Hold);
  // Standing still while it stays occupied, then clear: travel after the standstill dwell.
  TaskState state = TaskState::Hold;
  for (int i = 0; i < 12 && state != TaskState::Travel; ++i) {
    now += 100'000'000;
    const auto evidence = zone(i < 3 ? Coverage::Occupied : Coverage::Clear, now);
    runner.observe_motion(MeasuredMotion{now, 0.0}, true);
    state = runner.tick(now, RouteCursor{0, 0.0, 0.35, 2}, 0.35, evidence,
      MeasuredMotion{now, 0.0}, 0.0).outcome.state;
  }
  EXPECT_EQ(state, TaskState::Travel);
}

TEST(CrosswalkRoute, BindsEveryCrosswalkOnTheRouteToItsZoneInRouteOrder)
{
  auto overlay = uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml");
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"), overlay);
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, &edges);
  const auto crossings = crosswalk_routes(*course, *path);
  ASSERT_EQ(crossings.size(), 3U);
  EXPECT_EQ(crossings[0].crosswalk_id, "cw_junction_south");
  EXPECT_EQ(crossings[0].zone_id, "z_cw_junction_south");
  EXPECT_EQ(crossings[1].crosswalk_id, "cw_east_road");
  EXPECT_EQ(crossings[2].crosswalk_id, "cw_bottom_road");
  EXPECT_EQ(crossings[2].zone_id, "z_cw_bottom_road");
  // The start is 1.4 m before the junction's stop line; the crosswalk ends 6 cm before the line.
  EXPECT_NEAR(crossings[0].line.route_s_m, 1.4 - 0.405, 0.05);
  EXPECT_LT(crossings[0].line.route_s_m, crossings[1].line.route_s_m);
  EXPECT_LT(crossings[1].line.route_s_m, crossings[2].line.route_s_m);

  // A route crosswalk with nothing to observe its crossing in cannot be yielded to: refused.
  overlay.crosswalks[1].zone.clear();
  const auto unobserved = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"), overlay);
  const auto unobserved_path = uamc_course::plan_route_reference(
    *unobserved, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, nullptr);
  EXPECT_THROW(crosswalk_routes(*unobserved, *unobserved_path), std::invalid_argument);

  // A route with no crosswalk on it binds none.
  const auto ring = uamc_course::plan_route_reference(
    *course, "start_ring_318", {"318"}, "405", uamc_course::ReferenceConfig{}, nullptr);
  EXPECT_TRUE(crosswalk_routes(*course, *ring).empty());
}
}  // namespace uamc

namespace uamc
{
TEST(YieldHandler, AClearViewWithinTheReleaseWindowCarriesTheCarThroughTheHoldPoint)
{
  auto handler = windowed(1.5);
  EXPECT_EQ(handler.propose(at(1.2), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  // At the hold point, out of the turn, the camera sees only part of the crossing.
  EXPECT_EQ(handler.propose(at(2.4, kNow + 7'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(YieldHandler, AClearViewBeforeTheReleaseWindowDoesNotRelease)
{
  auto handler = windowed(1.5);
  EXPECT_EQ(handler.propose(at(0.7), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(2.4, kNow + 10'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::Wait);
}

TEST(YieldHandler, WithoutAReleaseWindowOnlyAClearViewAtTheHoldPointReleases)
{
  // The roundabout's binding: unchanged from T10.
  auto handler = windowed(0.0);
  EXPECT_EQ(handler.propose(at(1.2), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(2.4, kNow + 7'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::Wait);
}

TEST(YieldHandler, SomeoneSeenOnTheCrossingAfterAnEarlyReleaseHoldsTheCarAgain)
{
  auto handler = windowed(1.5);
  EXPECT_EQ(handler.propose(at(1.2), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  const auto seen = kNow + 4'000'000'000;
  EXPECT_EQ(handler.propose(at(1.9, seen), zone(Coverage::Occupied, seen)).hold,
    HoldDirective::ReleaseWhenStopped);  // not at the hold point yet
  EXPECT_EQ(handler.propose(at(2.4, seen + 3'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::Wait);
}

TEST(YieldHandler, AReleaseExpiresAfterTheTimeTheWindowTakesAtCruise)
{
  // Release at 1.2 m. The window and the stop distance (2.02 m) take 12.625 s at 0.16 m/s, plus
  // the 0.35 s evidence timeout: a release older than 12.975 s no longer counts.
  auto handler = windowed(1.5);
  EXPECT_EQ(handler.propose(at(1.2), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(2.4, kNow + 12'900'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(2.4, kNow + 13'000'000'000), zone(Coverage::Unknown, 0)).hold,
    HoldDirective::Wait);
}

TEST(YieldHandler, AnExpiredReleaseCanBeWonAgainOnAFreshClearView)
{
  auto handler = windowed(1.5);
  EXPECT_EQ(handler.propose(at(1.2), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  const auto later = kNow + 20'000'000'000;
  EXPECT_EQ(handler.propose(at(2.4, later), zone(Coverage::Unknown, 0)).hold, HoldDirective::Wait);
  EXPECT_EQ(handler.propose(at(2.4, later + 100'000'000), zone(Coverage::Clear, later + 100'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(YieldHandler, WithoutAReleaseWindowTheDecisionIsMadeAfreshEveryTick)
{
  // The roundabout's binding (T10): released at the hold point on a fresh clear ring, the car holds
  // again as soon as the ring is unknown, stale or occupied, and goes again on a fresh clear one.
  auto handler = windowed(0.0);
  EXPECT_EQ(handler.propose(at(2.4), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  const auto t1 = kNow + 100'000'000;
  EXPECT_EQ(handler.propose(at(2.4, t1), zone(Coverage::Unknown, t1)).hold, HoldDirective::Wait);
  const auto t2 = kNow + 200'000'000;
  EXPECT_EQ(handler.propose(at(2.4, t2), zone(Coverage::Clear, t2)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(handler.propose(at(2.4, t2 + 400'000'000), zone(Coverage::Clear, t2)).hold, HoldDirective::Wait);
  const auto t3 = t2 + 500'000'000;
  EXPECT_EQ(handler.propose(at(2.4, t3), zone(Coverage::Clear, t3)).hold, HoldDirective::ReleaseWhenStopped);
  const auto t4 = t3 + 100'000'000;
  EXPECT_EQ(handler.propose(at(2.4, t4), zone(Coverage::Occupied, t4)).hold, HoldDirective::Wait);
}
}  // namespace uamc
