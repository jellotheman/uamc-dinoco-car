#ifndef UAMC_MISSION__ROUTE_OBSTRUCTION_HPP_
#define UAMC_MISSION__ROUTE_OBSTRUCTION_HPP_

#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <vector>

#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "uamc_interfaces/msg/object_observation.hpp"
#include "uamc_assessment/assessment.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_mission/bypass.hpp"
#include "uamc_mission/bypass_car_guard.hpp"
#include "uamc_mission/costmap_clearance.hpp"
#include "uamc_mission/route_bypass.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/task_policy.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
// The ROS side of the route's obstruction bypass (T12): reads the range scan and the car's place
// on the route, and fills the obstruction evidence `RouteBypassHandler` decides from. The bypass is
// the `BypassReference` Basic uses, built from the route's line in place of the camera's lane. The
// bypass's clearance comes from the local costmap (B7); the scan gives the obstacle contact and the
// return alignment.
class RouteObstruction
{
public:
  struct Config
  {
    BypassGeometry geometry;
    uamc_assessment::Footprint footprint;
    double max_curvature{};
    double horizon_m{1.2};
    // The obstruction counts for the bypass departure when its contact is this near (hold + margin).
    double departure_contact_m{0.6};
    double sensor_timeout_s{0.35};
    // The local costmap the bypass's clearance is read from (B7, GC), and how old a grid may be: it is
    // published at 2 Hz, and a sim below real time stretches the wall-clock receipt check.
    std::string costmap_topic{"/local_costmap/costmap"};
    double costmap_timeout_s{1.5};
    // S-29 (B7): refuse to pass a detected car that cannot be classed as static. Off unless the task
    // declares moving traffic (none does yet; B10's task capabilities turn it on).
    bool refuse_cars{false};
    std::string objects_topic{"/perception/objects"};
    double objects_timeout_s{1.0};
    CarReach car_reach{};
    double standstill_speed_mps{0.015};
    // The car is back on the route within this lateral and heading error, held for the persistence.
    // The route task's value is the session's `route_bypass_aligned_lateral_m` (route_rules.yaml), which the
    // sim scorer reads too (0.06 m: an unconfirmed sim choice with no design basis, not a requirement: an
    // open item for the car). This default is for the unit tests.
    double aligned_lateral_m{0.06};
    double aligned_heading_rad{0.04};
    double aligned_persistence_s{0.5};
    std::vector<KeepOutPolygon> keep_out;
  };

  // Tracks the bypass points (the car's frame); `tracking` is true while the car drives the bypass.
  using Steering = std::function<std::optional<double>(
      const std::vector<BypassTrackingPoint> &, std::int64_t now_ns, bool tracking)>;

  RouteObstruction(
    rclcpp::Node & node, tf2_ros::Buffer & transforms, const uamc_course::ArcLengthPath & path,
    Config config, Steering steering);

  void reset();
  // Fills the obstruction fields of `evidence` for the live bypass handler.
  void observe(
    std::int64_t now_ns, double route_s_m, const std::optional<MeasuredMotion> & motion,
    const RouteBypassHandler & live, RouteEvidence & evidence);

  // S-16: how far ahead the footprint swept along `curvature` first meets the current scan, out to
  // `horizon_m`; empty when the scan is not current, a transform is missing or nothing is met.
  std::optional<double> lane_contact(std::int64_t now_ns, double curvature, double horizon_m);

private:
  struct Candidate
  {
    BypassReference reference;
    LaneAlignment checked;
    double origin_s_m;
    CoursePose pose;
    // The route's line at the departure as the odometry holds it: a point on it and its heading. The
    // matcher puts the car on the route whatever the offset (it has no sideways measurement away
    // from a line), so once the bypass has left the route only the odometry sees how far.
    CoursePose lane_in_odom;
    std::optional<const char *> refusal;
    CoursePose base_in_odom{0.0, 0.0, 0.0};  // the car at the departure, in odom: where the costmap check places the path
  };

  uamc_assessment::ScanTransform scan_transform(const sensor_msgs::msg::LaserScan & scan) const;
  std::optional<std::vector<ObjectSighting>> sightings(std::int64_t now_ns) const;

  const uamc_course::ArcLengthPath & path_;
  Config config_;
  Steering steering_;
  tf2_ros::Buffer & transforms_;
  Sample<sensor_msgs::msg::LaserScan::ConstSharedPtr> scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  Sample<nav_msgs::msg::OccupancyGrid::ConstSharedPtr> grid_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr grid_sub_;
  Sample<uamc_interfaces::msg::ObjectObservation::ConstSharedPtr> objects_;
  rclcpp::Subscription<uamc_interfaces::msg::ObjectObservation>::SharedPtr objects_sub_;
  std::optional<std::int64_t> still_since_ns_;
  std::optional<Candidate> candidate_;
  RouteAlignmentSettle settle_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_OBSTRUCTION_HPP_
