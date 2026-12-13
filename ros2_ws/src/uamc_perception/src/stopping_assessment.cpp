#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>
#include <tuple>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "uamc_assessment/assessment.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_task/task_definition.hpp"

#include "course_observations.hpp"

namespace uamc
{
namespace
{
using LaserScan = sensor_msgs::msg::LaserScan;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Features = uamc_interfaces::msg::CourseFeatures;
using Zones = uamc_interfaces::msg::ZoneObservation;
using Zone = uamc_interfaces::msg::ZoneState;
using Meta = uamc_interfaces::msg::ObservationMeta;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using uamc_assessment::Coverage;

static_assert(static_cast<int>(Coverage::Unknown) == Assessment::UNKNOWN);
static_assert(static_cast<int>(Coverage::Clear) == Assessment::CLEAR);
static_assert(static_cast<int>(Coverage::Occupied) == Assessment::OCCUPIED);
static_assert(static_cast<int>(Coverage::Unknown) == Zone::UNKNOWN);
static_assert(static_cast<int>(Coverage::Clear) == Zone::CLEAR);
static_assert(static_cast<int>(Coverage::Occupied) == Zone::OCCUPIED);
}  // namespace

class StoppingAssessment : public rclcpp::Node
{
public:
  StoppingAssessment()
  : Node("stopping_assessment"), transforms_(get_clock()), listener_(transforms_)
  {
    session_ = declare_parameter("session_id", std::string{});
    // Requests from any reference source the task declares are assessed; the source names come
    // from the task definition, not from this node.
    task_ = uamc::task::find_task(declare_parameter("task", std::string("obstacle_stop")));
    if (!task_) {
      throw std::invalid_argument("Unknown practice task");
    }
    if (declare_parameter("allow_unobserved_stopping_corridor", false)) {
      if (task_->id != "obstacle_stop") {
        throw std::invalid_argument("Incomplete stopping coverage is only allowed for Qualification");
      }
      sweep_coverage_ = uamc_assessment::SweepCoverage::PrioritizeDetectedObstacles;
    }
    wheelbase_ = declare_parameter<double>("wheelbase");
    footprint_ = {
      declare_parameter<double>("footprint_front"),
      declare_parameter<double>("footprint_rear"),
      declare_parameter<double>("footprint_half_width")
    };
    horizon_ = declare_parameter("assessment_horizon_m", 0.85);
    max_steering_ = declare_parameter<double>("max_steering");
    sensor_timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    command_timeout_ = declare_parameter("command_timeout_s", 0.2);
    const double positive_limits[] = {
      wheelbase_, horizon_, footprint_.front, footprint_.rear, footprint_.half_width,
      max_steering_, sensor_timeout_, command_timeout_
    };
    if (!std::all_of(std::begin(positive_limits), std::end(positive_limits),
      [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      horizon_ > 3.0 || max_steering_ >= 1.4)
    {
      throw std::invalid_argument("Invalid simulated stopping geometry");
    }

    if (declare_parameter("observe_course_marks", false)) {
      max_speed_ = declare_parameter<double>("max_speed");
      pair_skew_s_ = declare_parameter<double>("course_pair_max_skew_s");
      intersection_length_ = declare_parameter<double>("course_intersection_length_m");
      crossing_length_ = declare_parameter<double>("course_crosswalk_length_m");
      region_width_ = declare_parameter<double>("course_conflict_region_width_m");
      // The IDs the two conflict areas are published under (the session's Basic scene names them;
      // mission reads the same IDs). No defaults here or above (T8f-c): the session's Basic scene
      // is the one source of these numbers.
      intersection_zone_ = declare_parameter<std::string>("course_intersection_zone_id");
      crosswalk_zone_ = declare_parameter<std::string>("course_crosswalk_zone_id");
      if (!(max_speed_ > 0.0 && max_speed_ <= 0.24 &&
        pair_skew_s_ > 0.0 && pair_skew_s_ <= 0.10 && pair_skew_s_ <= sensor_timeout_ &&
        intersection_length_ > 0.0 && intersection_length_ <= 1.0 &&
        crossing_length_ > 0.0 && crossing_length_ <= 1.0 &&
        region_width_ > 0.0 && region_width_ <= 1.0 &&
        !intersection_zone_.empty() && !crosswalk_zone_.empty() &&
        intersection_zone_ != crosswalk_zone_))
      {
        throw std::invalid_argument("Invalid Basic observation geometry or source skew");
      }
      zones_ = create_publisher<Zones>("/perception/zones", 5);
      features_ = create_subscription<Features>(
        "/perception/course_features", rclcpp::QoS(5), [this](Features::ConstSharedPtr features) {
          feature_sample_.update(features, features->header.stamp);
          publish_crossing();
        });
    }

    assessments_ = create_publisher<Assessment>("/perception/stopping", 10);
    scans_ = create_subscription<LaserScan>(
      "/scan", rclcpp::SensorDataQoS(), [this](LaserScan::ConstSharedPtr scan) {
        scan_.update(scan, scan->header.stamp);
        if (scan_.value != scan) {
          return;
        }
        // A straight, unbound assessment remains available for readiness and Reset.
        publish(*scan, nullptr);
        if (zones_) {
          publish_crossing();
        }
      });
    requests_ = create_subscription<Request>(
      "/drive/request", rclcpp::QoS(5), [this](Request::ConstSharedPtr request) {
        const auto & steering = request->command.drive.steering_angle;
        const int64_t now_ns = now().nanoseconds();
        const auto source = uamc::task::parse_source(request->source);
        if (source && task_->has_reference_source(*source) &&
          request->identity.session_id == session_ &&
          !request->identity.run_id.empty() && std::isfinite(steering) &&
          std::abs(steering) <= max_steering_ + 1e-6 &&
          current_stamp(request->command.header.stamp, now_ns, command_timeout_) &&
          scan_.current(now_ns, sensor_timeout_))
        {
          publish(**scan_.value, request.get());
        }
      });
  }

private:
  ScanTransform scan_transform(const LaserScan & scan)
  {
    const auto transform = transforms_.lookupTransform(
      "base_link", scan.header.frame_id, rclcpp::Time(scan.header.stamp));
    tf2::Transform base_from_scan;
    tf2::fromMsg(transform.transform, base_from_scan);
    const auto & origin = base_from_scan.getOrigin();
    const auto & basis = base_from_scan.getBasis();
    return {origin.x(), origin.y(), {{
      {basis[0][0], basis[0][1], basis[0][2]},
      {basis[1][0], basis[1][1], basis[1][2]},
      {basis[2][0], basis[2][1], basis[2][2]}
    }}};
  }

  void publish_crossing()
  {
    const int64_t now_ns = now().nanoseconds();
    if (stamp_ns(scan_.stamp) <= published_scan_ns_ ||
      !scan_.current(now_ns, sensor_timeout_) ||
      !feature_sample_.current(now_ns, sensor_timeout_) ||
      !course_pair_matches(feature_sample_.stamp, scan_.stamp, pair_skew_s_))
    {
      return;
    }

    const auto & scan = **scan_.value;
    const auto & camera = **feature_sample_.value;
    // One LiDAR region check per conflict area whose camera mark is in view, anchored on that
    // mark; an area whose mark is not in view is not in the message (not observed).
    Zones result;
    result.header = scan.header;
    result.header.frame_id = "base_link";
    result.meta.source = Meta::SOURCE_LIDAR;
    result.meta.source_id = "stopping_assessment";
    // The pair the check was made from, in the documented order: the camera image, then the scan.
    result.meta.inputs.resize(2);
    result.meta.inputs[0].stamp = camera.header.stamp;
    result.meta.inputs[1].stamp = scan.header.stamp;
    result.meta.reason = camera.reason;
    if (camera.valid && camera.header.frame_id == "base_link") {
      try {
        const auto transform = scan_transform(scan);
        const uamc_assessment::Scan scan_values{
          scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges};
        const double skew_s = std::abs(stamp_ns(camera.header.stamp) - stamp_ns(scan_.stamp)) * 1e-9;
        const double translation = max_speed_ * skew_s;
        const double rotation = translation * std::tan(max_steering_) / wheelbase_;
        const CourseMark stop{
          camera.stop_line_observed, camera.stop_line_distance_m,
          camera.stop_line_lateral_m, camera.stop_line_yaw_rad};
        const CourseMark crossing{
          camera.crosswalk_observed, camera.crosswalk_distance_m,
          camera.crosswalk_lateral_m, camera.crosswalk_yaw_rad};
        const auto intersection = observe_course_region(
          scan_values, transform, stop, intersection_length_, region_width_, translation, rotation);
        const auto crosswalk = observe_course_region(
          scan_values, transform, crossing, crossing_length_, region_width_, translation, rotation);
        result.meta.valid = true;
        for (const auto & [id, mark, region] : {
            std::tuple{&intersection_zone_, &stop, &intersection},
            std::tuple{&crosswalk_zone_, &crossing, &crosswalk}})
        {
          if (mark->observed) {
            Zone zone;
            zone.zone_id = *id;
            zone.occupancy = static_cast<std::uint8_t>(region->coverage);
            zone.confidence = 1.0F;
            // The check either saw the whole region (clear or occupied) or could not (unknown).
            zone.coverage = region->coverage == Coverage::Unknown ? 0.0F : 1.0F;
            result.zones.push_back(std::move(zone));
          }
        }
        result.meta.reason = "Intersection: " + intersection.reason + "; crosswalk: " + crosswalk.reason;
      } catch (const tf2::TransformException &) {
        result.meta.reason = "Scan transform unavailable at acquisition time";
      }
    }
    zones_->publish(result);
    published_scan_ns_ = stamp_ns(scan_.stamp);
  }

  void publish(const LaserScan & scan, const Request * request)
  {
    Assessment result;
    result.header = scan.header;
    result.header.frame_id = "base_link";
    result.identity.session_id = session_;
    if (request) {
      result.identity.arm_id = request->identity.arm_id;
      result.identity.run_id = request->identity.run_id;
      result.request_source.stamp = request->command.header.stamp;
      result.lane_source.stamp = request->lane_source.stamp;
      result.steering_rad = request->command.drive.steering_angle;
    }
    try {
      const auto transform = scan_transform(scan);
      const uamc_assessment::Scan scan_values{
        scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges};
      // A request for negative speed (parking, the only task whose state allows it) is assessed
      // along its rear arc; the matching to the request is by stamp and steering as ever.
      const double curvature = std::tan(result.steering_rad) / wheelbase_;
      const bool backing = request && request->command.drive.speed < 0.0;
      const auto geometry = backing ?
        uamc_assessment::assess_reverse(scan_values, transform, footprint_, curvature, horizon_) :
        uamc_assessment::assess(
          scan_values, transform, footprint_, curvature, horizon_, sweep_coverage_);
      result.coverage = static_cast<uint8_t>(geometry.coverage);
      result.horizon_m = geometry.horizon_m;
      result.contact_travel_m = geometry.contact_travel_m;
      result.nearest_separation_m = geometry.nearest_separation_m;
      result.reason = geometry.reason;
    } catch (const tf2::TransformException &) {
      result.reason = "Scan transform unavailable at acquisition time";
    }
    assessments_->publish(result);
  }

  std::string session_;
  const uamc::task::TaskDefinition * task_{};
  uamc_assessment::SweepCoverage sweep_coverage_{uamc_assessment::SweepCoverage::RequireObserved};
  double wheelbase_{};
  double horizon_{};
  double max_steering_{};
  double sensor_timeout_{};
  double command_timeout_{};
  double max_speed_{};
  double pair_skew_s_{};
  double intersection_length_{};
  double crossing_length_{};
  double region_width_{};
  int64_t published_scan_ns_{};
  uamc_assessment::Footprint footprint_{};
  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  Sample<LaserScan::ConstSharedPtr> scan_;
  Sample<Features::ConstSharedPtr> feature_sample_;
  rclcpp::Subscription<Features>::SharedPtr features_;
  rclcpp::Publisher<Zones>::SharedPtr zones_;
  std::string intersection_zone_;
  std::string crosswalk_zone_;
  rclcpp::Subscription<LaserScan>::SharedPtr scans_;
  rclcpp::Subscription<Request>::SharedPtr requests_;
  rclcpp::Publisher<Assessment>::SharedPtr assessments_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::StoppingAssessment>());
  rclcpp::shutdown();
  return 0;
}
