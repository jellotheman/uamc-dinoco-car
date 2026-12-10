#pragma once

#include <memory>
#include <optional>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"

#include "odom_error.hpp"
#include "odom_rebaser.hpp"

namespace uamc::bringup
{

/// Simulation stand-in for the physical wheel-plus-IMU EKF's output: turns Gazebo's measured
/// odometry (/sim/odometry) into odom -> base_link on /tf and nav_msgs/Odometry on
/// /odometry/filtered. It never reads /sim/truth. With no error parameter set it rebases the
/// measured pose; with any set (sim-only error injection) it dead-reckons the perturbed twist.
class SimOdomRelay : public rclcpp::Node
{
public:
  static constexpr const char * kInputTopic = "/sim/odometry";
  static constexpr const char * kOutputTopic = "/odometry/filtered";
  static constexpr const char * kOdomFrame = "odom";
  static constexpr const char * kBaseFrame = "base_link";

  explicit SimOdomRelay(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void relay(const nav_msgs::msg::Odometry & message);

  OdomErrorParameters error_;
  OdomRebaser rebaser_;
  std::optional<OdomDeadReckoner> reckoner_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr subscription_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr publisher_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
};

}  // namespace uamc::bringup
