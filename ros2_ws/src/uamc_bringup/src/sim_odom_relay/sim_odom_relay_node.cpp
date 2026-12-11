#include "sim_odom_relay_node.hpp"

#include <cmath>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "uamc_assessment/angle.hpp"

namespace uamc::bringup
{

SimOdomRelay::SimOdomRelay(const rclcpp::NodeOptions & options)
: Node("sim_odom_relay", options)
{
  error_.speed_scale = declare_parameter("speed_scale", error_.speed_scale);
  error_.curvature_speed_shortfall =
    declare_parameter("curvature_speed_shortfall", error_.curvature_speed_shortfall);
  error_.shortfall_curvature_gain =
    declare_parameter("shortfall_curvature_gain", error_.shortfall_curvature_gain);
  error_.yaw_rate_scale = declare_parameter("yaw_rate_scale", error_.yaw_rate_scale);
  error_.yaw_rate_bias_rps = declare_parameter("yaw_rate_bias_rps", error_.yaw_rate_bias_rps);
  error_.validate();
  if (error_.active()) {
    reckoner_.emplace(error_);
    RCLCPP_WARN(
      get_logger(),
      "Odometry error injection is ON (speed_scale %.3f, curvature_speed_shortfall %.3f, "
      "yaw_rate_scale %.3f, yaw_rate_bias_rps %.4f): /odometry/filtered and odom -> base_link "
      "are dead-reckoned from the perturbed twist",
      error_.speed_scale, error_.curvature_speed_shortfall, error_.yaw_rate_scale,
      error_.yaw_rate_bias_rps);
  }
  publisher_ = create_publisher<nav_msgs::msg::Odometry>(kOutputTopic, 10);
  broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
  subscription_ = create_subscription<nav_msgs::msg::Odometry>(
    kInputTopic, rclcpp::SensorDataQoS(),
    [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {relay(*message);});
}

void SimOdomRelay::relay(const nav_msgs::msg::Odometry & message)
{
  const auto & position = message.pose.pose.position;
  const auto & q = message.pose.pose.orientation;
  const auto & linear = message.twist.twist.linear;
  const auto & angular = message.twist.twist.angular;
  if (!std::isfinite(position.x) || !std::isfinite(position.y) ||
    !std::isfinite(q.x + q.y + q.z + q.w) ||
    !std::isfinite(linear.x + linear.y + linear.z + angular.x + angular.y + angular.z))
  {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Ignoring a non-finite /sim/odometry pose or twist");
    return;
  }

  OdometrySample measured;
  measured.x = position.x;
  measured.y = position.y;
  measured.yaw = uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w);
  measured.twist = {linear.x, linear.y, linear.z, angular.x, angular.y, angular.z};
  measured.pose_covariance = message.pose.covariance;
  measured.twist_covariance = message.twist.covariance;
  const OdometrySample odom = reckoner_ ?
    reckoner_->step(measured, rclcpp::Time(message.header.stamp).seconds()) :
    rebaser_.rebase(measured);

  const double half_yaw = 0.5 * odom.yaw;
  nav_msgs::msg::Odometry out;
  out.header.stamp = message.header.stamp;
  out.header.frame_id = kOdomFrame;
  out.child_frame_id = kBaseFrame;
  out.pose.pose.position.x = odom.x;
  out.pose.pose.position.y = odom.y;
  out.pose.pose.orientation.z = std::sin(half_yaw);
  out.pose.pose.orientation.w = std::cos(half_yaw);
  out.pose.covariance = odom.pose_covariance;
  out.twist.twist.linear.x = odom.twist[0];
  out.twist.twist.linear.y = odom.twist[1];
  out.twist.twist.linear.z = odom.twist[2];
  out.twist.twist.angular.x = odom.twist[3];
  out.twist.twist.angular.y = odom.twist[4];
  out.twist.twist.angular.z = odom.twist[5];
  out.twist.covariance = odom.twist_covariance;
  publisher_->publish(out);

  geometry_msgs::msg::TransformStamped transform;
  transform.header = out.header;
  transform.child_frame_id = kBaseFrame;
  transform.transform.translation.x = odom.x;
  transform.transform.translation.y = odom.y;
  transform.transform.rotation = out.pose.pose.orientation;
  broadcaster_->sendTransform(transform);
}

}  // namespace uamc::bringup
