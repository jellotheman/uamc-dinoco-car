#include <algorithm>
#include <cmath>
#include <cstdint>
#include <iterator>
#include <memory>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "uamc_assessment/assessment.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
namespace
{
using Scan = sensor_msgs::msg::LaserScan;
using Request = uamc_interfaces::msg::DriveRequest;
using Assessment = uamc_interfaces::msg::StoppingAssessment;
using uamc_assessment::Coverage;

static_assert(static_cast<int>(Coverage::Unknown) == Assessment::UNKNOWN);
static_assert(static_cast<int>(Coverage::Clear) == Assessment::CLEAR);
static_assert(static_cast<int>(Coverage::Occupied) == Assessment::OCCUPIED);
}  // namespace

class StoppingAssessment : public rclcpp::Node
{
public:
  StoppingAssessment()
  : Node("stopping_assessment"), transforms_(get_clock()), listener_(transforms_)
  {
    session_ = declare_parameter("session_id", std::string{});
    wheelbase_ = declare_parameter("wheelbase", 0.232);
    footprint_ = {
      declare_parameter("footprint_front", 0.3),
      declare_parameter("footprint_rear", 0.1),
      declare_parameter("footprint_half_width", 0.125)
    };
    horizon_ = declare_parameter("assessment_horizon_m", 0.85);
    max_steering_ = declare_parameter("max_steering", 0.5);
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

    assessments_ = create_publisher<Assessment>("/perception/stopping", 10);
    scans_ = create_subscription<Scan>(
      "/scan", rclcpp::SensorDataQoS(), [this](Scan::ConstSharedPtr scan) {
        scan_.update(scan, scan->header.stamp);
        if (scan_.value != scan) {
          return;
        }
        // A straight, unbound assessment remains available for readiness and Reset.
        publish(*scan, nullptr);
      });
    requests_ = create_subscription<Request>(
      "/drive/request", rclcpp::QoS(5), [this](Request::ConstSharedPtr request) {
        const auto & steering = request->command.drive.steering_angle;
        const int64_t now_ns = now().nanoseconds();
        if (request->source == "lane_tracker" && request->session_id == session_ &&
          !request->run_id.empty() && std::isfinite(steering) &&
          std::abs(steering) <= max_steering_ + 1e-6 &&
          current_stamp(request->command.header.stamp, now_ns, command_timeout_) &&
          scan_.current(now_ns, sensor_timeout_))
        {
          publish(**scan_.value, request.get());
        }
      });
  }

private:
  void publish(const Scan & scan, const Request * request)
  {
    Assessment result;
    result.header = scan.header;
    result.header.frame_id = "base_link";
    result.session_id = session_;
    if (request) {
      result.arm_id = request->arm_id;
      result.run_id = request->run_id;
      result.request_stamp = request->command.header.stamp;
      result.lane_stamp = request->lane_stamp;
      result.steering_rad = request->command.drive.steering_angle;
    }
    try {
      const auto transform = transforms_.lookupTransform(
        "base_link", scan.header.frame_id, rclcpp::Time(scan.header.stamp));
      tf2::Transform base_from_scan;
      tf2::fromMsg(transform.transform, base_from_scan);
      const auto & origin = base_from_scan.getOrigin();
      const auto & basis = base_from_scan.getBasis();
      const uamc_assessment::ScanTransform scan_transform{
        origin.x(), origin.y(), {{
          {basis[0][0], basis[0][1], basis[0][2]},
          {basis[1][0], basis[1][1], basis[1][2]},
          {basis[2][0], basis[2][1], basis[2][2]}
        }}};
      const uamc_assessment::Scan scan_values{
        scan.angle_min, scan.angle_increment, scan.range_min, scan.range_max, scan.ranges};
      const auto geometry = uamc_assessment::assess(
        scan_values, scan_transform, footprint_, std::tan(result.steering_rad) / wheelbase_, horizon_);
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
  double wheelbase_{};
  double horizon_{};
  double max_steering_{};
  double sensor_timeout_{};
  double command_timeout_{};
  uamc_assessment::Footprint footprint_{};
  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  Sample<Scan::ConstSharedPtr> scan_;
  rclcpp::Subscription<Scan>::SharedPtr scans_;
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
