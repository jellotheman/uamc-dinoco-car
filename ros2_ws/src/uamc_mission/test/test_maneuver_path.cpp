#include <gtest/gtest.h>

#include <cmath>
#include <vector>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/maneuver_path.hpp"
#include "uamc_mission/parking_handler.hpp"
#include "uamc_mission/task_runner.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;
constexpr double kPi = 3.14159265358979323846;
constexpr std::int64_t kNow = 20'000'000'000;
constexpr std::int64_t kTimeout = 350'000'000;
const BayFrame kBay{{10.19, 0.546, kPi}, 0.765, 0.35};

ParkingConfig config()
{
  ParkingConfig result;
  result.footprint = {0.30, 0.10, 0.125};
  result.cruise_mps = 0.16;
  result.reverse_mps = 0.10;
  result.tuning.radius_m = 0.45;  // the start poses below are laid out for this radius
  result.tuning.tail_m = 0.10;
  result.evidence_timeout_ns = kTimeout;
  result.standstill_dwell_ns = 450'000'000;
  result.standstill_speed_mps = 0.015;
  return result;
}

// The bay as the route sees it: the car's rear axle at route position s is (11.58 - s, 0.9).
ParkingRoute route()
{
  ParkingRoute result;
  result.bay_id = "bay_s2";
  result.bay = kBay;
  result.inspect_s_m = 0.5;
  result.start_s_m = 2.0;
  return result;
}

HandlerInput at(double along, std::optional<std::int64_t> hold = std::nullopt,
  std::int64_t now = kNow)
{
  return HandlerInput{now, hold, RouteCursor{0, along, along, 2}, along};
}

RouteEvidence bay(Coverage state, std::int64_t stamp = kNow)
{
  RouteEvidence evidence;
  evidence.bay = state;
  evidence.bay_stamp_ns = stamp;
  return evidence;
}

AxlePose on_road(double u, double h = 0.0)
{
  // Bay frame u (west here) and the road 0.354 m north of the bay's centre line.
  return {kBay.centre.x - u, kBay.centre.y + 0.354, kBay.centre.yaw + h};
}

// A car on the road at the maneuver's start, stopped, with the bay known in the same frame.
RouteEvidence stopped(const AxlePose & car, Coverage state = Coverage::Clear)
{
  auto evidence = bay(state);
  evidence.car = car;
  evidence.bay_centre = kBay.centre;
  evidence.speed_mps = 0.0;
  return evidence;
}

// Drive a handler to the point where it plans: bay seen free, car at the stopping place, hold
// long enough.
ParkingHandler planned(ParkingHandler handler = ParkingHandler(route(), config()))
{
  handler.propose(at(0.2), bay(Coverage::Clear));
  handler.propose(at(1.95), bay(Coverage::Unknown));
  handler.propose(at(2.0, kNow - 600'000'000), stopped(on_road(0.75)));
  return handler;
}
}  // namespace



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
