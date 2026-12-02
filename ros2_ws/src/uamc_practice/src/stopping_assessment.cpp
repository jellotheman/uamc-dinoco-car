#include <algorithm>
#include <chrono>
#include <cmath>
#include <iterator>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.hpp"
#include "tf2_ros/transform_listener.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_practice/sample.hpp"

namespace uamc
{
namespace
{
using Scan = sensor_msgs::msg::LaserScan;
using Request = uamc_interfaces::msg::DriveRequest;
using Assessment = uamc_interfaces::msg::StoppingAssessment;
constexpr double CONTACT_STEP = 0.01;
constexpr double FOOTPRINT_PADDING = 0.009;
constexpr double FULL_CIRCLE = 6.283185307179586;
constexpr double GEOMETRY_EPSILON = 1e-6;

struct Footprint
{
  double front;
  double rear;
  double half_width;
};

struct Position
{
  double x;
  double y;
  double cos_yaw;
  double sin_yaw;
};

Position at_travel(double travel, double curvature)
{
  if (std::abs(curvature) < 1e-7) {
    return {travel, 0.0, 1.0, 0.0};
  }
  const double angle = curvature * travel;
  return {
    std::sin(angle) / curvature, (1.0 - std::cos(angle)) / curvature,
    std::cos(angle), std::sin(angle)
  };
}

double separation(double x, double y, const Footprint & footprint)
{
  return std::hypot(
    std::max({0.0, x - footprint.front, -footprint.rear - x}),
    std::max(0.0, std::abs(y) - footprint.half_width));
}

enum class BeamState {Invalid, Clear, Return};

struct Beam
{
  BeamState state{BeamState::Invalid};
  double dx{0.0};
  double dy{0.0};
  double initial_reach{0.0};
  double needed{0.0};
  bool in_path{false};
};

bool valid_scan(const Scan & scan)
{
  if (scan.ranges.size() < 3 || scan.ranges.size() > 10000) {
    return false;
  }
  const double span = scan.angle_increment * (scan.ranges.size() - 1);
  return
    std::isfinite(scan.angle_min) && std::isfinite(scan.angle_increment) &&
    scan.angle_increment > 0.0 && scan.angle_increment <= 0.01 &&
    span <= FULL_CIRCLE + GEOMETRY_EPSILON &&
    span + scan.angle_increment + GEOMETRY_EPSILON >= FULL_CIRCLE &&
    std::isfinite(scan.range_min) && std::isfinite(scan.range_max) &&
    scan.range_min >= 0.0 && scan.range_max > scan.range_min;
}

// Intersect one ray with a slab and narrow the interval along the ray.
bool clip_slab(double origin, double direction, double low, double high, double & near, double & far)
{
  if (std::abs(direction) <= GEOMETRY_EPSILON) {
    return origin >= low && origin <= high;
  }
  const double a = (low - origin) / direction;
  const double b = (high - origin) / direction;
  near = std::max(near, std::min(a, b));
  far = std::min(far, std::max(a, b));
  return near <= far;
}

double ray_reach(
  double origin_x, double origin_y, double direction_x, double direction_y,
  const Footprint & footprint)
{
  double near = 0.0;
  double far = std::numeric_limits<double>::infinity();
  const bool intersects = clip_slab(
    origin_x, direction_x, -footprint.rear, footprint.front, near, far) &&
    clip_slab(origin_y, direction_y, -footprint.half_width, footprint.half_width, near, far);
  return intersects ? far : 0.0;
}

void evaluate(
  const Scan & scan, const tf2::Transform & base_from_scan, const Footprint & footprint,
  double curvature, double horizon, Assessment & result)
{
  if (!valid_scan(scan)) {
    result.reason = "Practice requires a full azimuth scan with valid range and angular geometry";
    return;
  }
  const auto & normal = base_from_scan.getBasis().getColumn(2);
  if (std::hypot(normal.x(), normal.y()) > 0.05 || normal.z() < 0.99) {
    result.reason = "Scan plane is not horizontal";
    return;
  }

  const auto & scanner = base_from_scan.getOrigin();
  if (!(std::isfinite(scanner.x()) && std::isfinite(scanner.y()) &&
    separation(scanner.x(), scanner.y(), footprint) == 0.0))
  {
    result.reason = "Scan origin must lie inside the practice footprint";
    return;
  }

  // Bound motion of any corner between neighboring path samples. The padding
  // expands the coverage and detects contact conservatively along the curve.
  const double corner_radius = std::hypot(
    std::max(footprint.front, footprint.rear), footprint.half_width);
  const double padding = std::max(
    FOOTPRINT_PADDING, CONTACT_STEP / 2.0 * (1.0 + std::abs(curvature) * corner_radius));
  const Footprint padded{
    footprint.front + padding, footprint.rear + padding, footprint.half_width + padding};

  std::vector<Beam> beams(scan.ranges.size());
  for (std::size_t n = 0; n < beams.size(); ++n) {
    const double range = scan.ranges[n];
    auto & beam = beams[n];
    const double bearing = scan.angle_min + n * scan.angle_increment;
    const auto direction = base_from_scan.getBasis() * tf2::Vector3(
      std::cos(bearing), std::sin(bearing), 0.0);
    beam.dx = direction.x();
    beam.dy = direction.y();
    beam.initial_reach = ray_reach(scanner.x(), scanner.y(), beam.dx, beam.dy, padded);
    if (std::isinf(range) && range > 0.0) {
      beam.state = BeamState::Clear;
    } else if (std::isfinite(range) && range >= scan.range_min && range <= scan.range_max) {
      beam.state = BeamState::Return;
    }
  }

  const auto steps = static_cast<unsigned>(std::ceil(horizon / CONTACT_STEP));
  double contact = std::numeric_limits<double>::infinity();
  double clearance = contact;

  for (unsigned step = 0; step <= steps; ++step) {
    const double travel = horizon * step / steps;
    const auto pose = at_travel(travel, curvature);
    const double relative_x = scanner.x() - pose.x;
    const double relative_y = scanner.y() - pose.y;
    const double origin_x = relative_x * pose.cos_yaw + relative_y * pose.sin_yaw;
    const double origin_y = -relative_x * pose.sin_yaw + relative_y * pose.cos_yaw;

    // For every sampled pose interrogate the entire rectangle, including the
    // side swept by the rear corner during steering. The initial envelope
    // is the baseline for newly traversed space, and is also checked for hits.
    for (std::size_t n = 0; n < beams.size(); ++n) {
      auto & beam = beams[n];
      const double dx = beam.dx * pose.cos_yaw + beam.dy * pose.sin_yaw;
      const double dy = -beam.dx * pose.sin_yaw + beam.dy * pose.cos_yaw;
      beam.needed = std::max(beam.needed, ray_reach(origin_x, origin_y, dx, dy, padded));

      const double range = scan.ranges[n];
      if (beam.state == BeamState::Return && !beam.in_path &&
        separation(origin_x + range * dx, origin_y + range * dy, padded) == 0.0)
      {
        beam.in_path = true;
        contact = std::min(contact, travel);
        const double x = scanner.x() + range * beam.dx;
        const double y = scanner.y() + range * beam.dy;
        clearance = std::min(clearance, separation(x, y, footprint));
      }
    }
  }

  for (std::size_t index = 0; index < beams.size(); ++index) {
    const auto & beam = beams[index];
    if (beam.needed <= beam.initial_reach + GEOMETRY_EPSILON) {
      continue;
    }
    if (beam.needed > scan.range_max || beam.initial_reach < scan.range_min) {
      result.reason = "Swept footprint extends outside scan ranges";
      return;
    }
    if (beam.state == BeamState::Invalid) {
      result.reason = "Invalid beam inside swept footprint";
      return;
    }
    if (beam.state == BeamState::Return && !beam.in_path &&
      scan.ranges[index] + GEOMETRY_EPSILON < beam.needed)
    {
      result.reason = "Occluded swept footprint";
      return;
    }
  }

  result.coverage = std::isfinite(contact) ? Assessment::OCCUPIED : Assessment::CLEAR;
  result.horizon_m = horizon;
  result.contact_travel_m = contact;
  result.nearest_separation_m = clearance;
  result.reason = result.coverage == Assessment::OCCUPIED ?
    "LiDAR return in swept footprint" : "Clear to assessed horizon";
}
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
      evaluate(scan, base_from_scan, footprint_, std::tan(result.steering_rad) / wheelbase_, horizon_, result);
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
  Footprint footprint_{};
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
