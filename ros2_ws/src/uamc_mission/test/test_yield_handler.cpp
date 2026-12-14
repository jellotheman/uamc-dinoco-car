#include <gtest/gtest.h>

#include <algorithm>
#include <memory>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/crosswalk_route.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_mission/yield_handler.hpp"

namespace uamc
{
namespace
{
const std::string kData = UAMC_COURSE_DATA_DIR;

// A route by overlay start, via nodes and end; `radius` is the reference's minimum radius.
struct Fixture { std::string start; std::vector<std::string> via; std::string to; double radius; };
const Fixture SIGNAL_TWICE{"start_route", {"318", "333", "261"}, "330", 0.25};
const Fixture RING_TWICE{"start_ring_318", {"318", "333", "321"}, "405", 0.25};
// The real route tasks (uamc_bringup/test/data/course_task_setup.json).
const Fixture SIGNAL_JUNCTION{"start_route", {"56"}, "330", 0.411};
const Fixture ROUNDABOUT_405{"start_ring_318", {"318"}, "405", 0.411};
const Fixture ROUNDABOUT_397{"start_ring_318", {"318"}, "397", 0.411};
const Fixture ROUNDABOUT_367{"start_ring_318", {"318"}, "367", 0.411};
const Fixture INTERMEDIATE{"start_route", {"318", "333"}, "227", 0.411};

struct Planned {
  std::shared_ptr<const uamc_course::CourseSnapshot> course;
  std::shared_ptr<const uamc_course::ArcLengthPath> path;
  std::vector<uamc_course::EdgeId> edges;
};
Planned plan(const Fixture & f)
{
  Planned p;
  p.course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
  p.path = uamc_course::plan_route_reference(
    *p.course, f.start, f.via, f.to, uamc_course::ReferenceConfig{f.radius, 0.05}, &p.edges);
  return p;
}
// The message of the std::invalid_argument `call` throws, or "" when it throws none.
template<typename F> std::string refusal(F call)
{
  try {call();} catch (const std::invalid_argument & e) {return e.what();}
  return "";
}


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

TEST(YieldHandler, AStoppingCrosswalkStopsAtAClearCrossingThenGoes)
{
  YieldHandler h(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16, 0.30, 350'000'000, 1.5, true);
  EXPECT_EQ(h.propose(at(0.35), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  auto held = at(0.35, kNow + 50'000'000); held.hold_started_ns = kNow + 20'000'000;
  EXPECT_EQ(h.propose(held, zone(Coverage::Clear, held.now_ns)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(h.propose(at(0.36, kNow + 600'000'000), zone(Coverage::Clear, kNow + 600'000'000)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_EQ(h.propose(at(0.71, kNow + 900'000'000), zone(Coverage::Unknown, kNow + 900'000'000)).hold, HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(h.done());
}

TEST(YieldHandler, AStoppingCrosswalkGoesOnAWholeClearViewFromItsWindow)
{
  YieldHandler h(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16, 0.30, 350'000'000, 1.5, true);
  EXPECT_NE(h.propose(at(-0.5), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  const auto t = kNow + 5'000'000'000;
  EXPECT_EQ(h.propose(at(0.35, t), zone(Coverage::Unknown, t)).hold, HoldDirective::Wait);
  auto held = at(0.35, t + 100'000'000); held.hold_started_ns = t + 50'000'000;
  EXPECT_EQ(h.propose(held, zone(Coverage::Unknown, held.now_ns)).hold, HoldDirective::ReleaseWhenStopped);
}

TEST(YieldHandler, AStoppingCrosswalkSeenOccupiedDuringItsStopWaitsForAClearView)
{
  YieldHandler h(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16, 0.30, 350'000'000, 1.5, true);
  EXPECT_NE(h.propose(at(-0.5), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  auto held = at(0.35, kNow + 1'000'000'000); held.hold_started_ns = kNow + 900'000'000;
  EXPECT_EQ(h.propose(held, zone(Coverage::Occupied, held.now_ns)).hold, HoldDirective::Wait);
  held.now_ns = kNow + 2'000'000'000;
  EXPECT_EQ(h.propose(held, zone(Coverage::Unknown, held.now_ns)).hold, HoldDirective::Wait);
  held.now_ns = kNow + 3'000'000'000;
  EXPECT_EQ(h.propose(held, zone(Coverage::Clear, held.now_ns)).hold, HoldDirective::ReleaseWhenStopped);
}

TEST(YieldHandler, AnOccupiedCrosswalkHoldsTheCarOutsideIt)
{
  auto handler = crosswalk();
  const auto proposal = handler.propose(at(0.35), zone(Coverage::Occupied));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.handler.c_str(), "crosswalk");
  EXPECT_STREQ(proposal.narrative.activity, "waiting_crosswalk");
  EXPECT_FALSE(handler.done());
}

TEST(YieldHandler, TheRouteMarginIsTheSessionsNumber)
{
  // The crosswalk is 1.0 m along and the rear axle at 0.40 m: 0.60 m from the line. With the 0.15 m margin
  // the stop target is 0.45 m, inside the 0.52 m stop distance, so the car holds. With no margin it is
  // 0.60 m, outside it, and the car is still on its way to the hold point.
  const auto occupied = zone(Coverage::Occupied);
  auto default_margin = crosswalk();
  EXPECT_EQ(default_margin.propose(at(0.40), occupied).hold, HoldDirective::Wait);
  YieldHandler no_margin(kCrosswalkYield, {uamc_course::StopRule::Yield, 1.0}, "z_cw", 0.52, 0.16, 0.30,
    350'000'000, 0.0, false, StopTargetLimits{0.30, 0.0});
  EXPECT_NE(no_margin.propose(at(0.40), occupied).hold, HoldDirective::Wait);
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

TEST(CrosswalkRoute, EachPassOfARepeatedCrosswalkIsItsOwnVisit)
{
  const auto p = plan(SIGNAL_TWICE);
  std::vector<std::pair<double, int>> south;
  for (const auto & crossing : crosswalk_routes(*p.course, *p.path)) {
    if (crossing.crosswalk_id == "cw_junction_south") {
      south.emplace_back(crossing.line.route_s_m, crossing.visit);
    } else {
      EXPECT_EQ(crossing.visit, 1) << crossing.crosswalk_id;
    }
  }
  ASSERT_EQ(south.size(), 2U);
  EXPECT_NEAR(south[0].first, 1.04, 0.01);
  EXPECT_EQ(south[0].second, 1);
  EXPECT_NEAR(south[1].first, 25.44, 0.01);
  EXPECT_EQ(south[1].second, 2);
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

// --- Stop lines mean stop (T12 rules, REQ-BASIC-01) -------------------------------------------

namespace uamc
{
namespace
{
// A stop line 1.0 m along: the shared yield rule with a full stop first, on the junction's zone.
YieldHandler stop_line()
{
  return YieldHandler(kStopLineYield, {uamc_course::StopRule::Stop, 1.0}, "z_cw", 0.52, 0.16, 0.30,
           350'000'000, 0.0, true);
}

HandlerInput held_at(double along, std::int64_t now, std::int64_t hold_started)
{
  return HandlerInput{now, hold_started, RouteCursor{0, 0.0, along, 2}, along};
}
}  // namespace

TEST(StopLineYield, AClearJunctionStillNeedsAFullStopFirst)
{
  auto handler = stop_line();
  // Approaching, it cruises; at the hold point a clear junction does not let it roll through.
  EXPECT_EQ(handler.propose(at(0.0), zone(Coverage::Clear)).hold, HoldDirective::ReleaseWhenStopped);
  const auto proposal = handler.propose(at(0.35), zone(Coverage::Clear));
  EXPECT_EQ(proposal.hold, HoldDirective::Wait);
  EXPECT_STREQ(proposal.handler.c_str(), "stop_line");
  EXPECT_STREQ(proposal.narrative.activity, "waiting_stop_line");
  // Once the hold is in force, a clear view from before the hold began is not enough...
  EXPECT_EQ(handler.propose(held_at(0.36, kNow + 200'000'000, kNow + 100'000'000),
    zone(Coverage::Clear, kNow)).hold, HoldDirective::Wait);
  // ...a fresh one taken during the hold asks the hold engine for release after its measured
  // standstill dwell.
  const auto later = kNow + 300'000'000;
  EXPECT_EQ(handler.propose(held_at(0.36, later, kNow + 100'000'000), zone(Coverage::Clear, later)).hold,
    HoldDirective::ReleaseWhenStopped);
}

TEST(StopLineYield, ItStopsWithAMeasuredStandstillThenCrossesWithoutStoppingAgain)
{
  TaskRunner<RouteEvidence> runner("stop", {"stop_line"},
    [](std::string_view, double, std::size_t) {return std::make_unique<YieldHandler>(stop_line());},
    0.16, 0.015, 0.45);
  auto now = kNow;
  // Arriving at the hold point at speed with the junction clear: a hold begins.
  EXPECT_EQ(runner.tick(now, RouteCursor{0, 0.0, 0.35, 2}, 0.35, zone(Coverage::Clear, now),
    MeasuredMotion{now, 0.12}, 0.0).outcome.state, TaskState::Hold);
  // It only travels after the standstill dwell (0.45 s at or below 0.015 m/s).
  std::int64_t travel_ns = 0;
  for (int i = 0; i < 20 && !travel_ns; ++i) {
    now += 100'000'000;
    const double speed = i < 3 ? 0.05 : 0.0;
    runner.observe_motion(MeasuredMotion{now, speed}, true);
    if (runner.tick(now, RouteCursor{0, 0.0, 0.37, 2}, 0.37, zone(Coverage::Clear, now),
      MeasuredMotion{now, speed}, 0.0).outcome.state == TaskState::Travel)
    {
      travel_ns = now;
    }
  }
  ASSERT_GT(travel_ns, 0);
  EXPECT_GE(travel_ns - (kNow + 400'000'000), 450'000'000);  // standing still from the 4th tick
  // Moving off through the hold point on a clear junction: no second stop.
  for (int i = 0; i < 3; ++i) {
    now += 100'000'000;
    runner.observe_motion(MeasuredMotion{now, 0.08}, true);
    EXPECT_EQ(runner.tick(now, RouteCursor{0, 0.0, 0.38 + 0.01 * i, 2}, 0.38 + 0.01 * i,
      zone(Coverage::Clear, now), MeasuredMotion{now, 0.08}, 0.0).outcome.state, TaskState::Travel);
  }
}

TEST(StopLineYield, PassingTheHoldPointAfterReleaseCommitsEntry)
{
  auto handler = stop_line();
  ASSERT_EQ(handler.propose(at(0.35), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  const auto hold = kNow + 100'000'000;
  const auto ready = hold + 500'000'000;
  ASSERT_EQ(handler.propose(held_at(0.35, ready, hold), zone(Coverage::Clear, ready)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());  // the engine is still holding on the proposal tick

  // The engine has released after the dwell. Still short of the unmargined hold point
  // (1.0 - 0.52 = 0.48 m), the car can yield to a new occupied observation.
  const auto moving = ready + 200'000'000;
  EXPECT_EQ(handler.propose(at(0.38, moving), zone(Coverage::Clear, moving)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());

  // Past the hold point with only a partial view, it commits but does not hand off yet.
  const auto past_hold_point = moving + 700'000'000;
  EXPECT_EQ(handler.propose(at(0.49, past_hold_point), zone(Coverage::Unknown, past_hold_point)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());
  const auto later = past_hold_point + 300'000'000;
  EXPECT_EQ(handler.propose(at(0.54, later), zone(Coverage::Occupied, later)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_FALSE(handler.done());

  const auto crossed = later + 1'100'000'000;
  EXPECT_EQ(handler.propose(at(0.71, crossed), zone(Coverage::Occupied, crossed)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
}

TEST(StopLineYield, AfterTheStopAnOccupiedJunctionHoldsUntilItClears)
{
  auto handler = stop_line();
  handler.propose(at(0.35), zone(Coverage::Clear));
  const auto hold = kNow + 100'000'000;
  EXPECT_EQ(handler.propose(held_at(0.36, hold + 100'000'000, hold), zone(Coverage::Occupied, hold)).hold,
    HoldDirective::Wait);
  EXPECT_EQ(handler.propose(held_at(0.36, hold + 900'000'000, hold),
    zone(Coverage::Clear, hold + 900'000'000)).hold, HoldDirective::ReleaseWhenStopped);
}

// A stop line held 1.0 m short, at a crosswalk's near edge (review 7.2, S-14; Q-2: commit to entry
// at the stop point). After its full stop the car goes on a clear view; a zone seen occupied once
// its front is past the stop point does not stop it on the crosswalk.
TEST(StopLineYield, HeldShortOfACrosswalkItIsCommittedOnceItsFrontPassesTheStopPoint)
{
  YieldHandler handler(kStopLineYield, {uamc_course::StopRule::Stop, 2.0, 1.0}, "z_cw", 0.52, 0.16,
    0.30, 350'000'000, 0.0, true);
  EXPECT_EQ(handler.propose(at(0.35), zone(Coverage::Clear)).hold, HoldDirective::Wait);
  const auto hold = kNow + 100'000'000;
  const auto later = hold + 200'000'000;
  EXPECT_EQ(handler.propose(held_at(0.36, later, hold), zone(Coverage::Clear, later)).hold,
    HoldDirective::ReleaseWhenStopped);
  // The engine released the hold; the car moves off and its front passes the stop point.
  EXPECT_EQ(handler.propose(at(0.37, later + 600'000'000), zone(Coverage::Clear, later + 600'000'000)).hold,
    HoldDirective::ReleaseWhenStopped);
  const auto seen = later + 2'000'000'000;
  EXPECT_EQ(handler.propose(at(0.75, seen), zone(Coverage::Occupied, seen)).hold,
    HoldDirective::ReleaseWhenStopped);
  EXPECT_TRUE(handler.done());
}

TEST(StopLineYield, HeldShortOfACrosswalkAnOccupiedZoneBeforeTheStopPointStillHolds)
{
  YieldHandler handler(kStopLineYield, {uamc_course::StopRule::Stop, 2.0, 1.0}, "z_cw", 0.52, 0.16,
    0.30, 350'000'000, 0.0, true);
  handler.propose(at(0.35), zone(Coverage::Clear));
  const auto hold = kNow + 100'000'000;
  handler.propose(held_at(0.36, hold + 200'000'000, hold), zone(Coverage::Clear, hold + 200'000'000));
  handler.propose(at(0.37, hold + 800'000'000), zone(Coverage::Clear, hold + 800'000'000));
  // Front at 0.98 m, short of the stop point at 1.0 m: an occupied zone still holds it there.
  const auto seen = hold + 900'000'000;
  EXPECT_EQ(handler.propose(at(0.68, seen), zone(Coverage::Occupied, seen)).hold, HoldDirective::Wait);
  EXPECT_FALSE(handler.done());
}

TEST(StopLineRoute, BindsEveryStopKindLineOnTheRouteToItsZone)
{
  auto overlay = uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml");
  const auto build = [&]() {
      return uamc_course::CourseSnapshot::build(
        uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"), overlay);
    };
  const auto course = build();
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, nullptr);
  // The signal and yield lines are not stops. The drawing's keep-right approach bars are mirrored for
  // the route's own lane at the two junctions the route enters (T12 rules): the north junction on its
  // second pass and the bottom road's T.
  const auto mirrored = stop_line_routes(*course, *path);
  ASSERT_EQ(mirrored.size(), 2U);
  EXPECT_EQ(mirrored[0].line_id, "sl_junction_north");
  EXPECT_EQ(mirrored[0].zone_id, "z_junction_north_conflict");
  EXPECT_EQ(mirrored[1].line_id, "sl_bottom_road");
  EXPECT_EQ(mirrored[1].zone_id, "z_bottom_road_conflict");
  EXPECT_LT(mirrored[0].line.route_s_m, mirrored[1].line.route_s_m);

  // A stop line on the route (the east road, past the junction) binds to the zone it names.
  overlay.stop_lines.push_back({"sl_test", 1281, 0.05, "stop", "z_junction_north_exit"});
  const auto with_stop = build();
  const auto stop_path = uamc_course::plan_route_reference(
    *with_stop, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, nullptr);
  const auto stops = stop_line_routes(*with_stop, *stop_path);
  ASSERT_EQ(stops.size(), 3U);
  const auto test_line = std::find_if(stops.begin(), stops.end(),
    [](const StopLineRoute & stop) {return stop.line_id == "sl_test";});
  ASSERT_NE(test_line, stops.end());
  EXPECT_EQ(test_line->zone_id, "z_junction_north_exit");
  EXPECT_EQ(test_line->line.rule, uamc_course::StopRule::Stop);
  const auto crosswalks = crosswalk_routes(*with_stop, *stop_path);
  EXPECT_LT(test_line->line.route_s_m, crosswalks[1].line.route_s_m);  // before cw_east_road

  // A stop line with no zone to check its junction in cannot be bound: refused.
  overlay.stop_lines.back().zone.clear();
  const auto unobserved = build();
  const auto unobserved_path = uamc_course::plan_route_reference(
    *unobserved, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, nullptr);
  EXPECT_THROW(stop_line_routes(*unobserved, *unobserved_path), std::invalid_argument);
}
}  // namespace uamc
