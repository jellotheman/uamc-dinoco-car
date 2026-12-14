// The one stop-position decider (T8f-b): the camera's stop line when it is seen where the route
// says it should be, otherwise the route position with a margin. No ROS, no clock.
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/stop_target.hpp"
#include "uamc_mission/signal_handler.hpp"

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

constexpr std::uint8_t LOCALISED = 2;
constexpr std::uint8_t DEAD_RECKONING = 3;

HandlerInput on_route(double route_s, std::uint8_t status = LOCALISED)
{
  HandlerInput input;
  input.route = RouteCursor{1, route_s, route_s, status};
  input.along_track_m = route_s;
  return input;
}

HandlerInput without_route(double odometry_m)
{
  HandlerInput input;
  input.along_track_m = odometry_m;
  return input;
}

const ExpectedStop LINE{uamc_course::StopRule::Stop, 5.0};

TEST(StopTarget, WithoutACourseTheCameraLineIsTheTarget)
{
  const auto target = decide_stop_target(0.62, std::nullopt, without_route(3.0), {});
  EXPECT_EQ(target.source, StopTargetSource::Camera);
  ASSERT_TRUE(target.distance_m);
  EXPECT_DOUBLE_EQ(*target.distance_m, 0.62);
  EXPECT_EQ(decide_stop_target(std::nullopt, std::nullopt, without_route(3.0), {}).source,
    StopTargetSource::None);
}

TEST(StopTarget, ACameraLineNearTheExpectedPlaceWins)
{
  // The route says the line is 0.60 m ahead; the camera sees it 0.55 m ahead.
  const auto target = decide_stop_target(0.55, LINE, on_route(4.40), {});
  EXPECT_EQ(target.source, StopTargetSource::Camera);
  EXPECT_DOUBLE_EQ(*target.distance_m, 0.55);
}

TEST(StopTarget, ACameraLineFarFromTheExpectedPlaceIsNotTrusted)
{
  // 1.5 m ahead by the route, 0.40 m by the camera: another mark. The route gives the position,
  // with the margin (stop short, because the route position is the coarser one).
  StopTargetLimits limits;
  const auto target = decide_stop_target(0.40, LINE, on_route(3.50), limits);
  EXPECT_EQ(target.source, StopTargetSource::Route);
  EXPECT_NEAR(*target.distance_m, 1.5 - limits.route_margin_m, 1e-12);
}

TEST(StopTarget, WithoutACameraLineTheRouteGivesTheDistanceWithAMargin)
{
  StopTargetLimits limits;
  const auto target = decide_stop_target(std::nullopt, LINE, on_route(4.0), limits);
  EXPECT_EQ(target.source, StopTargetSource::Route);
  EXPECT_NEAR(*target.distance_m, 1.0 - limits.route_margin_m, 1e-12);
}

TEST(StopTarget, RouteUncertaintyMovesTheStoppingTargetEarlier)
{
  const auto target = decide_stop_target(std::nullopt, LINE, on_route(4.0), {});
  ASSERT_TRUE(target.distance_m);
  EXPECT_NEAR(*target.distance_m, 0.85, 1e-12);
}

TEST(StopTarget, ALineAlreadyPassedByTheRouteIsNotBehind)
{
  StopTargetLimits limits;
  const auto target = decide_stop_target(std::nullopt, LINE, on_route(5.2), limits);
  EXPECT_EQ(target.source, StopTargetSource::Route);
  EXPECT_DOUBLE_EQ(*target.distance_m, 0.0);
}

TEST(StopTarget, AnUntrustedRouteIsNeverUsedForThePosition)
{
  // Dead reckoning, or no cursor at all: the camera line stands alone, as in Basic.
  EXPECT_EQ(decide_stop_target(std::nullopt, LINE, on_route(4.0, DEAD_RECKONING), {}).source,
    StopTargetSource::None);
  EXPECT_EQ(decide_stop_target(std::nullopt, LINE, without_route(4.0), {}).source,
    StopTargetSource::None);
  const auto camera = decide_stop_target(0.8, LINE, on_route(4.0, DEAD_RECKONING), {});
  EXPECT_EQ(camera.source, StopTargetSource::Camera);
  EXPECT_DOUBLE_EQ(*camera.distance_m, 0.8);
}

TEST(StopTarget, ANonFiniteCameraDistanceIsNoCameraLine)
{
  EXPECT_EQ(decide_stop_target(std::nan(""), std::nullopt, without_route(0.0), {}).source,
    StopTargetSource::None);
  EXPECT_EQ(decide_stop_target(std::nan(""), LINE, on_route(4.0), {}).source, StopTargetSource::Route);
}

// --- Never stop on a crosswalk (T12 rules, REQ-BASIC-02, REQ-ROUTE-02) ---------------------------

// The Intermediate signal line lies 3.7 cm past its crosswalk: a hold at the line would leave the car
// on the crossing. Route positions: the crosswalk from 1.04 to 1.39 m, the line at 1.43 m.
const std::vector<RouteSpan> kCrosswalkBeforeLine{{1.04, 1.39}};
// How far behind its stop point a holding car can reach: route margin 0.15, stop target 0.22,
// front 0.30 and rear 0.10 m.
constexpr double kReach = 0.15 + 0.22 + 0.30 + 0.10;

TEST(HoldShort, AStopPointThatWouldLeaveTheFootprintOnACrosswalkMovesToItsNearEdge)
{
  const auto line = hold_short_of_crosswalks({uamc_course::StopRule::Signal, 1.43},
      kCrosswalkBeforeLine, kReach);
  EXPECT_DOUBLE_EQ(line.route_s_m, 1.43);  // the line itself stays where it is
  EXPECT_NEAR(line.hold_short_m, 0.39, 1e-12);
  EXPECT_NEAR(line.hold_s_m(), 1.04, 1e-12);
}

TEST(HoldShort, ACrosswalkOutOfReachOrBeyondTheLineChangesNothing)
{
  // Behind the car's reach at the hold, beyond the line, or the crosswalk's own near edge.
  for (const auto & spans : {std::vector<RouteSpan>{{0.20, 0.55}}, std::vector<RouteSpan>{{1.45, 1.80}},
      std::vector<RouteSpan>{{1.43, 1.78}}, std::vector<RouteSpan>{}})
  {
    EXPECT_DOUBLE_EQ(hold_short_of_crosswalks({uamc_course::StopRule::Stop, 1.43}, spans, kReach)
      .hold_short_m, 0.0);
  }
}

TEST(HoldShort, HoldingShortOfOneCrosswalkMustNotLeaveTheCarOnTheOneBeforeIt)
{
  const auto line = hold_short_of_crosswalks({uamc_course::StopRule::Stop, 3.0},
      {{2.30, 2.65}, {1.60, 1.95}}, kReach);
  EXPECT_NEAR(line.hold_s_m(), 1.60, 1e-12);
}

TEST(HoldShort, TheStopTargetIsTheHoldPointWithTheSameMargin)
{
  StopTargetLimits limits;
  const auto line = hold_short_of_crosswalks({uamc_course::StopRule::Signal, 5.0},
      {{4.60, 4.95}}, kReach);
  const auto route = decide_stop_target(std::nullopt, line, on_route(4.0), limits);
  EXPECT_EQ(route.source, StopTargetSource::Route);
  EXPECT_NEAR(*route.distance_m, 0.60 - limits.route_margin_m, 1e-12);
  // A camera line agreeing with the route is still the line itself; the car holds short of it by
  // the same distance as on the route alone.
  const auto camera = decide_stop_target(1.05, line, on_route(4.0), limits);
  EXPECT_EQ(camera.source, StopTargetSource::Camera);
  EXPECT_NEAR(*camera.distance_m, 1.05 - 0.40, 1e-12);
}

TEST(HoldShort, FindsTheCrosswalksTheRoutePasses)
{
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  const auto spans = crosswalk_spans(*course, *path);
  // cw_junction_south, cw_east_road and cw_bottom_road, each 0.35 m, in route order.
  ASSERT_EQ(spans.size(), 3U);
  EXPECT_NEAR(spans[0].near_s_m, 1.04, 0.05);
  for (const auto & span : spans) {EXPECT_NEAR(span.far_s_m - span.near_s_m, 0.35, 1e-9);}
  EXPECT_LT(spans[0].near_s_m, spans[1].near_s_m);
  const auto junction = expected_stop_ahead(*course, *path, "sl_junction_south", 0.0);
  ASSERT_TRUE(junction);
  EXPECT_NEAR(hold_short_of_crosswalks(*junction, spans, kReach).hold_s_m(), spans[0].near_s_m, 1e-9);
}

// --- Sign cross-check ----------------------------------------------------------------------

TEST(SignCheck, ASignThatAgreesWithTheOverlayRuleChangesNothing)
{
  EXPECT_EQ(check_sign("stop", uamc_course::StopRule::Stop), SignCheck::Agrees);
  EXPECT_EQ(check_sign("yield", uamc_course::StopRule::Yield), SignCheck::Agrees);
}

TEST(SignCheck, ASignThatDisagreesIsAMismatch)
{
  EXPECT_EQ(check_sign("stop", uamc_course::StopRule::Yield), SignCheck::Mismatch);
  EXPECT_EQ(check_sign("stop", uamc_course::StopRule::Signal), SignCheck::Mismatch);
  EXPECT_EQ(check_sign("yield", uamc_course::StopRule::Stop), SignCheck::Mismatch);
}

TEST(SignCheck, SignsThatSayNothingAboutTheStopRuleAreNotChecked)
{
  EXPECT_EQ(check_sign("roundabout", uamc_course::StopRule::Yield), SignCheck::NotARuleSign);
  EXPECT_EQ(check_sign("parking", uamc_course::StopRule::Stop), SignCheck::NotARuleSign);
}

// --- The expected line from the overlay and the route ------------------------------------------

TEST(ExpectedStop, ComesFromTheOverlayLineAndItsPlaceOnTheRoute)
{
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  const auto junction = expected_stop_ahead(*course, *path, "sl_junction_south", 0.0);
  ASSERT_TRUE(junction);
  EXPECT_EQ(junction->rule, uamc_course::StopRule::Signal);
  EXPECT_NEAR(junction->route_s_m, 1.41, 0.05);  // the start is about 1.4 m before the line (overlay r2, T8g)
  const auto ring = expected_stop_ahead(*course, *path, "sl_ring_318", 0.0);
  ASSERT_TRUE(ring);
  EXPECT_EQ(ring->rule, uamc_course::StopRule::Yield);
  EXPECT_GT(ring->route_s_m, junction->route_s_m);
  // Ahead means ahead: from past the line there is no expectation on this one-pass route.
  EXPECT_FALSE(expected_stop_ahead(*course, *path, "sl_junction_south", junction->route_s_m + 1.0));
  // Not on the route, or not a line.
  EXPECT_FALSE(expected_stop_ahead(*course, *path, "sl_ring_342", 0.0));
  EXPECT_FALSE(expected_stop_ahead(*course, *path, "no_such_line", 0.0));
}

TEST(SignalRoute, SelectsTheAssignedMovementAndItsExitZoneFromTheRoute)
{
  auto overlay = uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml");
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"), overlay);
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{}, &edges);
  const auto all = signal_routes(*course, *path, edges);
  ASSERT_EQ(all.size(), 1U);
  const auto * signal = &all[0];
  EXPECT_EQ(signal->visit, 1);
  EXPECT_EQ(signal->movement_id, "tl_junction_to_56");
  EXPECT_EQ(signal->exit_zone_id, "z_junction_north_exit");
  EXPECT_NEAR(signal->line.route_s_m, 1.41, 0.05);
}

TEST(SignalRoute, TheRealSignalRoutesBindAsBefore)
{
  for (const auto & f : {SIGNAL_JUNCTION, INTERMEDIATE}) {
    const auto p = plan(f);
    const auto all = signal_routes(*p.course, *p.path, p.edges);
    ASSERT_EQ(all.size(), 1U) << f.start;
    const auto * signal = &all[0];
    EXPECT_EQ(signal->visit, 1);
    EXPECT_EQ(signal->movement_id, "tl_junction_to_56");
    EXPECT_EQ(signal->exit_zone_id, "z_junction_north_exit");
    EXPECT_NEAR(signal->line.route_s_m, 1.41, 0.01);
  }
}
TEST(PairPasses, EachLinePassTakesTheFirstMovementAfterIt)
{
  const auto pairs = pair_passes({1.4, 25.8}, {2.0, 26.4});
  ASSERT_EQ(pairs.size(), 2U);
  EXPECT_EQ(pairs[0], std::make_pair(1.4, 2.0));
  EXPECT_EQ(pairs[1], std::make_pair(25.8, 26.4));
}

TEST(PairPasses, ALinePassWithoutAMovementIsRefused)
{
  EXPECT_THROW(pair_passes({1.4, 25.8}, {2.0}), std::invalid_argument);
  EXPECT_THROW(pair_passes({1.4}, {2.0, 26.4}), std::invalid_argument);
  EXPECT_THROW(pair_passes({1.4, 25.8}, {26.0, 26.4}), std::invalid_argument);  // none after 1.4 before 25.8
}

TEST(SignalRoutes, BindsEachPassOfATwoPassRouteInRouteOrder)
{
  const auto p = plan(SIGNAL_TWICE);
  const auto all = signal_routes(*p.course, *p.path, p.edges);
  ASSERT_EQ(all.size(), 2U);
  EXPECT_EQ(all[0].visit, 1);
  EXPECT_EQ(all[1].visit, 2);
  EXPECT_NEAR(all[0].line.route_s_m, 1.41, 0.01);
  EXPECT_NEAR(all[1].line.route_s_m, 25.81, 0.01);
  for (const auto & visit : all) {
    EXPECT_EQ(visit.signal_id, "tl_junction");
    EXPECT_EQ(visit.movement_id, "tl_junction_to_56");
    EXPECT_EQ(visit.exit_zone_id, "z_junction_north_exit");
  }
  EXPECT_GT(all[1].exit_clear_s_m, 25.81);
}

TEST(SignalRoutes, TheVisitReadIsTheFirstNotYetCleared)
{
  const auto p = plan(SIGNAL_TWICE);
  const auto all = signal_routes(*p.course, *p.path, p.edges);
  ASSERT_EQ(all.size(), 2U);
  EXPECT_EQ(signal_visit_at(all, 1.41), 0U);
  EXPECT_EQ(signal_visit_at(all, all[0].exit_clear_s_m + 0.01), 1U);
  EXPECT_EQ(signal_visit_at(all, 27.9), 1U);
  const std::vector<SignalRoute> one{all[0]};
  EXPECT_EQ(signal_visit_at(one, 0.0), 0U);
  EXPECT_EQ(signal_visit_at(one, 27.9), 0U);
}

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
}  // namespace
}  // namespace uamc
