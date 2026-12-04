#ifndef UAMC_MISSION__BASIC_COURSE_HPP_
#define UAMC_MISSION__BASIC_COURSE_HPP_

#include <deque>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/crossing_occupancy.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_mission/basic_bypass.hpp"
#include "uamc_mission/basic_policy.hpp"
#include "uamc_mission/qualification_policy.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_tracking/lane_steering.hpp"

namespace uamc
{
class BasicCourse
{
public:
  using Lane = uamc_interfaces::msg::LaneObservation;
  using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
  using Status = uamc_interfaces::msg::MissionStatusV2;

  struct Command
  {
    BasicDecision decision;
    double steering_rad;
  };

  BasicCourse(
    rclcpp::Node & node, TrackingLimits tracking, QualificationLimits qualification,
    double sensor_timeout);
  void start();
  void end();
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);
  void observe_straight(const Assessment & message);
  void publish_idle(const rclcpp::Time & time, const Status & status);
  Command step(
    const rclcpp::Time & time, const Status & status,
    const Sample<Lane::ConstSharedPtr> & lane, std::optional<double> lane_steering,
    std::optional<MeasuredMotion> motion);

private:
  using State = uamc_interfaces::msg::BasicStateV2;
  using Features = uamc_interfaces::msg::CourseFeatures;
  using Occupancy = uamc_interfaces::msg::CrossingOccupancy;
  using Scan = sensor_msgs::msg::LaserScan;

  bool collect_occupancy(std::int64_t now_ns, BasicEvidence & evidence) const;
  void assess_departure(
    const Sample<Lane::ConstSharedPtr> & lane, const LaneAlignment & alignment,
    BasicEvidence & evidence);
  void publish_state(
    const rclcpp::Time & time, const Status & status,
    const BasicDecision & decision, const BasicEvidence & evidence);
  bool captured_while_still(const Time & stamp) const;

  TrackingLimits tracking_;
  BasicLimits limits_;
  BasicBypassGeometry geometry_;
  uamc_assessment::Footprint footprint_;
  double sensor_timeout_;
  double pair_skew_s_{};
  double paint_clear_half_width_m_{};
  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  Sample<Features::ConstSharedPtr> course_;
  Sample<Occupancy::ConstSharedPtr> occupancy_;
  Sample<Scan::ConstSharedPtr> scan_;
  Sample<Assessment> straight_;
  std::deque<Features::ConstSharedPtr> course_history_;
  std::optional<BasicPolicy> policy_;
  std::optional<BasicDecision> last_decision_;
  std::optional<std::int64_t> still_since_;
  std::optional<BasicBypassReference> candidate_;
  std::optional<double> bypass_started_m_;
  double candidate_origin_m_{};
  Time candidate_scan_stamp_{};
  uamc_assessment::Coverage candidate_coverage_{uamc_assessment::Coverage::Unknown};
  Time reference_since_{};

  rclcpp::Subscription<Features>::SharedPtr course_sub_;
  rclcpp::Subscription<Occupancy>::SharedPtr occupancy_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_COURSE_HPP_
