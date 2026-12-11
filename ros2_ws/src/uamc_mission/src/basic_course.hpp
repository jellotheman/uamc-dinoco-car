#ifndef UAMC_MISSION__BASIC_COURSE_HPP_
#define UAMC_MISSION__BASIC_COURSE_HPP_

#include <deque>
#include <functional>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/crossing_occupancy.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_mission/bypass.hpp"
#include "uamc_mission/course_context.hpp"
#include "uamc_mission/basic_policy.hpp"
#include "uamc_mission/task_policy.hpp"
#include "uamc_mission/steering_hold.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_task/task_definition.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
class BasicCourse
{
public:
  using Lane = uamc_interfaces::msg::LaneObservation;
  using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
  using Status = uamc_interfaces::msg::MissionStatusV2;

  // Tracks a lane observation through the mission's reference adapter and
  // lane tracker; the course only needs to know whether it can be tracked.
  using LaneTracking = std::function<TrackResult(const Lane::ConstSharedPtr &)>;

  // Tracks the bypass's re-anchored points (rear-axle frame, as fresh as `now_ns`) through the
  // mission's reference adapter and bypass tracker. `holds_last_steering` is set for an odom-frame
  // tracker, which can miss a tick the way the lane tracker can (see SteeringHold).
  struct BypassTracking
  {
    std::function<TrackResult(const std::vector<BypassTrackingPoint> &, std::int64_t now_ns)> track;
    bool holds_last_steering{false};
  };

  struct Command
  {
    BasicDecision decision;
    double steering_rad;
  };

  BasicCourse(
    rclcpp::Node & node, TrackerConfig tracking, LaneTracking lane_tracking,
    BypassTracking bypass_tracking, DriveLimits drive_limits, double sensor_timeout,
    const uamc::task::TaskDefinition & task, const CourseContext & course);
  void start();
  void end();
  void observe_lane(const Lane::ConstSharedPtr & message);
  void observe_motion(std::optional<MeasuredMotion> motion, bool continuous);
  void observe_straight(const Assessment & message);
  void publish_idle(const rclcpp::Time & time, const Status & status);
  Command step(
    const rclcpp::Time & time, const Status & status,
    const Sample<Lane::ConstSharedPtr> & lane, std::optional<double> lane_steering,
    std::optional<MeasuredMotion> motion);

private:
  using State = uamc_interfaces::msg::TaskState;
  using Features = uamc_interfaces::msg::CourseFeatures;
  using Occupancy = uamc_interfaces::msg::CrossingOccupancy;
  using Scan = sensor_msgs::msg::LaserScan;

  // Clearance-checked bypass departure candidate. `checked_alignment` is the
  // lane alignment the path was built from and clearance-checked against,
  // `lane_stamp` the image acquisition of that lane observation, `scan_stamp`
  // the clearance-check scan, and `origin_m` the axle progress where the
  // candidate was built. Steering in WaitBypass and Bypass uses this value.
  struct BypassCandidate
  {
    BypassReference reference;
    LaneAlignment checked_alignment;
    Time lane_stamp;
    Time scan_stamp;
    uamc_assessment::Coverage coverage{uamc_assessment::Coverage::Unknown};
    double origin_m{};
  };

  struct LaneSample
  {
    Time stamp;
    LaneAlignment alignment;
  };

  bool collect_occupancy(std::int64_t now_ns, BasicEvidence & evidence) const;
  void assess_departure(
    std::int64_t now_ns, const LaneAlignment & alignment, BasicEvidence & evidence);
  void publish_state(
    const rclcpp::Time & time, const Status & status,
    const BasicDecision & decision, const BasicEvidence & evidence);
  bool captured_while_still(const Time & stamp) const;
  // `tracking` is true while the vehicle drives the bypass; only then may a missed tick of an
  // odom-frame tracker be bridged with the last steering.
  std::optional<double> bypass_steering(
    const std::vector<BypassTrackingPoint> & points, std::int64_t now_ns, bool tracking);

  // The task definition: the task ID and the handler list the policy runs.
  const uamc::task::TaskDefinition & task_;
  std::string course_revision_;
  TrackerConfig tracking_;
  LaneTracking lane_tracking_;
  BypassTracking bypass_tracking_;
  SteeringHold bypass_hold_;
  std::string bypass_cannot_track_reason_;
  rclcpp::Logger logger_;
  BasicLimits limits_;
  BypassGeometry geometry_;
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
  std::deque<LaneSample> lane_history_;
  std::deque<Features::ConstSharedPtr> course_history_;
  std::deque<Scan::ConstSharedPtr> scan_history_;
  std::deque<Assessment> straight_history_;
  std::optional<BasicPolicy> policy_;
  std::optional<BasicDecision> last_decision_;
  std::optional<std::int64_t> still_since_;
  std::optional<BypassCandidate> candidate_;
  std::optional<double> bypass_started_m_;  // Bypass departure anchor, set once when the policy departs.
  Time reference_since_{};
  // Counts the changes of reference_since_ in this run (TaskState.epoch).
  std::uint32_t epoch_{};

  rclcpp::Subscription<Features>::SharedPtr course_sub_;
  rclcpp::Subscription<Occupancy>::SharedPtr occupancy_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Publisher<State>::SharedPtr publisher_;
  rclcpp::Publisher<uamc_interfaces::msg::DecisionRecord>::SharedPtr records_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__BASIC_COURSE_HPP_
