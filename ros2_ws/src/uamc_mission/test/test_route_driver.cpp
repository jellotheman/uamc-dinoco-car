// The sim-only route driver in a kinematic loop (no Gazebo): a bicycle-model car, the real
// route on the real graph and the pure pursuit tracker through the reference adapter.
#include <cmath>
#include <memory>
#include <string>

#include "gtest/gtest.h"
#include "uamc_assessment/angle.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_mission/route_driver.hpp"

namespace
{
using uamc::PlanarPose;

const std::string kData = UAMC_COURSE_DATA_DIR;
constexpr double kWheelbase = 0.232;

PlanarPose compose(const PlanarPose & a, const PlanarPose & b)
{
  return {a.x + std::cos(a.yaw) * b.x - std::sin(a.yaw) * b.y,
    a.y + std::sin(a.yaw) * b.x + std::cos(a.yaw) * b.y, uamc_assessment::wrap_angle(a.yaw + b.yaw)};
}

TEST(RouteDriver, OdomFromCourseIsTheInverseOfWhatTheCarImplies)
{
  const PlanarPose truth{4.0, 1.0, 0.7};
  const PlanarPose odom{-1.5, 2.0, -0.3};
  const auto origin = uamc::odom_from_course_of(truth, odom);
  // The car in odom is the course origin's pose in odom composed with the car's pose in the course.
  const auto car = compose({origin.x, origin.y, origin.yaw}, truth);
  EXPECT_NEAR(car.x, odom.x, 1e-9);
  EXPECT_NEAR(car.y, odom.y, 1e-9);
  EXPECT_NEAR(uamc_assessment::wrap_angle(car.yaw - odom.yaw), 0.0, 1e-9);
}

TEST(RouteDriver, DrivesTheWholeRouteWithinAFewCentimetresWithAnOffsetOdometryFrame)
{
  const auto course = uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
  const auto path = uamc_course::plan_route_reference(*course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  uamc::TrackerConfig config;
  config.name = "route";
  config.wheelbase_m = kWheelbase;
  config.lookahead_m = 0.50;
  config.max_steering_rad = 0.50;
  config.max_reference_age_s = 0.5;
  auto tracker = uamc::load_tracker("uamc_tracking/PurePursuitTracker", config);
  uamc::RouteDriver driver(path, tracker);

  const PlanarPose start = {path->at(0.0).x, path->at(0.0).y, path->at(0.0).yaw};
  PlanarPose truth = start;
  const PlanarPose odom_frame{3.0, -2.0, 0.4};  // odom is the course frame, moved
  const double dt = 0.033;
  std::int64_t now = 1'000'000'000;
  double worst = 0.0;
  bool finished = false;
  std::string first_note;
  double stuck_s = 0.0;
  for (int step = 0; step < 6000 && !finished; ++step) {
    // The odometry frame: the car's pose seen from a frame at odom_frame (course <- odom).
    const double c = std::cos(odom_frame.yaw);
    const double s = std::sin(odom_frame.yaw);
    const double dx = truth.x - odom_frame.x;
    const double dy = truth.y - odom_frame.y;
    const PlanarPose odom{c * dx + s * dy, -s * dx + c * dy,
      uamc_assessment::wrap_angle(truth.yaw - odom_frame.yaw)};
    const auto command = driver.step(truth, odom, 0.16, 0.0, now);
    finished = command.finished;
    if (command.speed_mps == 0.0 && !finished && first_note.empty()) {
      first_note = command.note;
      stuck_s = driver.s();
    }
    truth.x += command.speed_mps * std::cos(truth.yaw) * dt;
    truth.y += command.speed_mps * std::sin(truth.yaw) * dt;
    truth.yaw = uamc_assessment::wrap_angle(
      truth.yaw + command.speed_mps * std::tan(command.steering_rad) / kWheelbase * dt);
    now += static_cast<std::int64_t>(dt * 1e9);
    worst = std::max(worst, std::fabs(path->project(truth.x, truth.y, driver.s() - 0.5, driver.s() + 1.0).d));
  }
  EXPECT_TRUE(finished) << "first standstill at s = " << stuck_s << ": " << first_note;
  EXPECT_GT(driver.s(), path->length() - 0.4);
  EXPECT_LT(worst, 0.12) << "worst cross-track error " << worst << " m";
}
}  // namespace
