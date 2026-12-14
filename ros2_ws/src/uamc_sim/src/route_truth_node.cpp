#include <cmath>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uamc_course/course_route.hpp"
#include "uamc_sim/route_truth.hpp"
#include "uamc_sim_guard/session_guard.hpp"

namespace
{
class RouteTruthNode : public rclcpp::Node
{
public:
  RouteTruthNode() : Node("route_truth")
  {
    const auto session = declare_parameter<std::string>("session_file", "");
    uamc_sim_guard::require_simulation("route truth", session, get_parameter("use_sim_time").as_bool());
    const auto setup = uamc_course::declare_route_setup(*this);
    if (!setup) {throw std::runtime_error("route truth requires a course and planned route");}
    samples_.emplace(uamc_course::build_course_route(*setup).path);
    truth_ = create_publisher<uamc_interfaces::msg::RouteProgress>("/sim/route_truth", 20);
    pose_ = create_subscription<geometry_msgs::msg::PoseStamped>("/sim/truth", 10,
      [this](const geometry_msgs::msg::PoseStamped & pose) {
        const auto & q = pose.pose.orientation;
        const double norm2 = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
        if (!std::isfinite(norm2) || std::abs(norm2 - 1.) > 0.01) {return;}
        const auto sample = samples_->update(pose.header.stamp, pose.pose.position.x,
            pose.pose.position.y, uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w));
        if (sample) {truth_->publish(*sample);}
      });
  }

private:
  std::optional<uamc_sim::RouteTruthSamples> samples_;
  rclcpp::Publisher<uamc_interfaces::msg::RouteProgress>::SharedPtr truth_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<RouteTruthNode>());
  } catch (const std::exception & error) {
    RCLCPP_ERROR(rclcpp::get_logger("route_truth"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
