#ifndef UAMC_MISSION__ROUTE_DRIVER_HPP_
#define UAMC_MISSION__ROUTE_DRIVER_HPP_

#include <cstdint>
#include <memory>
#include <string>

#include "uamc_course/reference.hpp"
#include "uamc_mission/reference_adapter.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
struct PlanarPose
{
  double x{0.0};
  double y{0.0};
  double yaw{0.0};
};

struct RouteDriverConfig
{
  double cruise_mps{0.16};        // the simulator's practice speed (practice_limits.yaml)
  // How much of the route is handed to the tracker. Pure pursuit reads the first point past its
  // lookahead in a path ordered by forward x, which a long window around a tight corner is not.
  double window_m{0.80};
  double stop_before_end_m{0.10}; // stops this far before the route's last point
  double max_reference_age_s{0.5};
};

struct RouteDriverCommand
{
  double speed_mps{0.0};
  double steering_rad{0.0};
  bool finished{false};
  std::string note;  // why the speed is zero, if it is
};

// SIMULATION ONLY check harness (Increment 3, T5). It moves the car along the course's reference
// route through the tracker seam so the course matcher can be scored under real wheel and
// odometry dynamics. It is NOT the behaviour layer and not the car's driver:
//
//  - it takes the car's true pose (`/sim/truth`), standing in for the lane tracker that keeps the
//    real car in its lane. The odometry the matcher is scored on still carries whatever error the
//    simulator injects (`odom_error:=car_like`);
//  - the reference route window is placed in `odom` with the transform the true pose and the
//    (drifting) odometry imply, so an odom-frame tracker (the Nav2 host) sees a consistent path;
//  - it has no authority, no hold rules and no stop-line behaviour. It does not drive on the
//    car, and a real run needs T9 onward to drive the route through mission and authority.
class RouteDriver
{
public:
  RouteDriver(
    std::shared_ptr<const uamc_course::ArcLengthPath> path, std::shared_ptr<Tracker> tracker,
    RouteDriverConfig config = {});

  // One control step. `odom` is the rear-axle pose in odom at the same time as `truth` in the
  // course frame; speed and yaw rate are the odometry's twist.
  RouteDriverCommand step(
    const PlanarPose & truth, const PlanarPose & odom, double odom_speed_mps,
    double odom_yaw_rate_rps, std::int64_t now_ns);

  double s() const {return s_;}

private:
  std::shared_ptr<const uamc_course::ArcLengthPath> path_;
  std::shared_ptr<Tracker> tracker_;
  RouteDriverConfig config_;
  ReferenceAdapter adapter_;
  PlanarPose odom_;
  double s_{0.0};
  bool started_{false};
  bool tracked_once_{false};
};

// Pose of the course frame's origin in odom, from the car's pose in each (the inverse of the
// transform a course matcher publishes as map -> odom).
OdomFromCourse odom_from_course_of(const PlanarPose & truth, const PlanarPose & odom);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_DRIVER_HPP_
