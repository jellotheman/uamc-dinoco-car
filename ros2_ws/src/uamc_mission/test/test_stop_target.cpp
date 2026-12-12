// The one stop-position decider (T8f-b): the camera's stop line when it is seen where the route
// says it should be, otherwise the route position with a margin. No ROS, no clock.
#include <cmath>
#include <optional>
#include <string>

#include "gtest/gtest.h"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_mission/stop_target.hpp"
#include "uamc_mission/signal_handler.hpp"

namespace uamc
{
namespace
{
const std::string kData = UAMC_COURSE_DATA_DIR;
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
  const auto signal = signal_route(*course, *path, edges);
  ASSERT_TRUE(signal);
  EXPECT_EQ(signal->movement_id, "tl_junction_to_56");
  EXPECT_EQ(signal->exit_zone_id, "z_junction_north_exit");
  EXPECT_NEAR(signal->line.route_s_m, 1.41, 0.05);
}
}  // namespace
}  // namespace uamc
