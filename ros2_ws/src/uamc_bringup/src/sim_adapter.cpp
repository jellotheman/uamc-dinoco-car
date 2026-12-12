#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <stdexcept>
#include <string>

#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;
using AuthorizedDrive = uamc_interfaces::msg::AuthorizedDriveV2;
using BackendStatus = uamc_interfaces::msg::BackendStatus;
using MotionFeedback = uamc_interfaces::msg::MotionFeedback;

class SimAdapter : public rclcpp::Node
{
public:
  SimAdapter() : Node("sim_adapter")
  {
    session_ = declare_parameter("session_id", "");
    backend_ = declare_parameter("backend_session_id", "");
    wheelbase_ = declare_parameter<double>("wheelbase");
    max_speed_ = declare_parameter("max_speed", 0.24);
    max_steering_ = declare_parameter<double>("max_steering");
    if (session_.empty() || backend_.empty() || !(wheelbase_ > 0.0) ||
      !(max_speed_ > 0.0) || !(max_steering_ > 0.0 && max_steering_ < 1.5))
    {
      throw std::invalid_argument("Invalid simulator session or motion envelope");
    }

    velocity_ = create_publisher<geometry_msgs::msg::Twist>("/sim/cmd_vel", 1);
    status_ = create_publisher<BackendStatus>("/sim/backend", 5);
    feedback_ = create_publisher<MotionFeedback>("/feedback/motion", 5);
    commands_ = create_subscription<AuthorizedDrive>(
      "/drive/authorized", rclcpp::QoS(1),
      [this](AuthorizedDrive::ConstSharedPtr message) {receive(*message);});
    odometry_ = create_subscription<nav_msgs::msg::Odometry>(
      "/sim/odometry", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr message) {measure(*message);});
    timer_ = create_wall_timer(20ms, [this]() {publish();});
  }

private:
  void receive(const AuthorizedDrive & message)
  {
    if (message.identity.session_id != session_ || message.backend_session_id != backend_ ||
      message.sequence <= sequence_)
    {
      return;
    }

    sequence_ = message.sequence;
    const auto stamp = rclcpp::Time(message.command.header.stamp).nanoseconds();
    const auto age = now().nanoseconds() - stamp;
    const auto & drive = message.command.drive;
    if (stamp <= 0 || age < -10000000 || age > 150000000 || message.command.header.frame_id != "base_link" ||
      !std::isfinite(drive.speed) || !std::isfinite(drive.steering_angle) ||
      // Negative speed is the parking task's reverse; motion authority alone grants it.
      std::abs(drive.speed) > max_speed_ + 1e-6 ||
      std::abs(drive.steering_angle) > max_steering_ + 1e-6 ||
      (drive.speed != 0.0 && (message.identity.arm_id.empty() || message.identity.run_id.empty())))
    {
      desired_ = geometry_msgs::msg::Twist{};
      command_received_ = {};
      velocity_->publish(desired_);
      return;
    }

    command_received_ = SteadyClock::now();
    command_stamp_ = stamp;
    desired_ = geometry_msgs::msg::Twist{};
    desired_.linear.x = drive.speed;
    desired_.angular.z = drive.speed * std::tan(drive.steering_angle) / wheelbase_;
    if (drive.speed == 0.0) {
      velocity_->publish(desired_);
    }
  }

  void measure(const nav_msgs::msg::Odometry & message)
  {
    // Only the simulator's motion measurement is used. Pose never leaves this adapter.
    MotionFeedback feedback;
    feedback.header = message.header;
    feedback.header.frame_id = "base_link";
    feedback.backend_session_id = backend_;
    const auto & twist = message.twist.twist.linear;
    feedback.speed_mps = std::hypot(twist.x, twist.y);
    feedback.valid = std::isfinite(feedback.speed_mps) &&
      rclcpp::Time(message.header.stamp).nanoseconds() > 0;
    feedback.reason = feedback.valid ? "Simulated rear-axle speed" : "Invalid simulator speed";
    feedback_->publish(feedback);
  }

  bool bridge_available()
  {
    const auto endpoints = get_subscriptions_info_by_topic(velocity_->get_topic_name());
    return std::any_of(endpoints.begin(), endpoints.end(), [this](const auto & endpoint) {
      return endpoint.node_name() == "practice_command_bridge" && endpoint.node_namespace() == "/" &&
        endpoint.topic_type() == "geometry_msgs/msg/Twist" &&
        rclcpp::qos_check_compatible(velocity_->get_actual_qos(), endpoint.qos_profile()).
        compatibility == rclcpp::QoSCompatibility::Ok;
    });
  }

  void publish()
  {
    const auto wall = SteadyClock::now();
    const auto stamp = now().nanoseconds();
    if (stamp < clock_stamp_) {
      clock_reset_ = true;
    }
    if (stamp > clock_stamp_) {
      clock_advanced_ = wall;
    }
    clock_stamp_ = stamp;

    BackendStatus status;
    status.header.stamp = now();
    status.backend_session_id = backend_;
    status.ready = !clock_reset_ && stamp > 0 && wall - clock_advanced_ <= 150ms &&
      bridge_available();
    if (clock_reset_) {
      status.reason = "Simulation clock reset requires a new session";
    } else if (!status.ready) {
      status.reason = "Waiting for simulation clock or command bridge";
    } else {
      status.reason = "Gazebo command bridge matched";
    }
    status_->publish(status);

    const auto age = stamp - command_stamp_;
    const bool current = status.ready && wall - command_received_ <= 150ms &&
      age >= -10000000 && age <= 150000000;
    velocity_->publish(current ? desired_ : geometry_msgs::msg::Twist{});
  }

  std::string session_;
  std::string backend_;
  double wheelbase_{};
  double max_speed_{};
  double max_steering_{};
  uint64_t sequence_{};
  int64_t command_stamp_{};
  int64_t clock_stamp_{};
  bool clock_reset_{false};
  SteadyClock::time_point command_received_{};
  SteadyClock::time_point clock_advanced_{};
  geometry_msgs::msg::Twist desired_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr velocity_;
  rclcpp::Publisher<BackendStatus>::SharedPtr status_;
  rclcpp::Publisher<MotionFeedback>::SharedPtr feedback_;
  rclcpp::Subscription<AuthorizedDrive>::SharedPtr commands_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::SimAdapter>());
  rclcpp::shutdown();
  return 0;
}
