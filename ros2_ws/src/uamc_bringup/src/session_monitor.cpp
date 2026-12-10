#include <algorithm>
#include <chrono>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/session_setup.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using RecorderStatus = uamc_interfaces::msg::RecorderStatus;
using SessionSetup = uamc_interfaces::msg::SessionSetup;

class SessionMonitor : public rclcpp::Node
{
public:
  SessionMonitor() : Node("session_monitor")
  {
    bag_path_ = declare_parameter("bag_path", "");
    recorder_name_ = declare_parameter("recorder_name", "uamc_recorder");
    required_topics_ = declare_parameter<std::vector<std::string>>("required_topics", std::vector<std::string>{});
    // Simulation unless the launch says the session is on the car.
    setup_.environment = declare_parameter("environment", "Simulation");
    setup_.mode = "Autonomous practice";
    setup_.profile = declare_parameter("profile", "");
    setup_.course = declare_parameter("course", "");
    setup_.task = declare_parameter("task", "obstacle_stop");
    setup_.obstacle = declare_parameter("obstacle", "in_path");
    setup_.revision = declare_parameter("revision", "unknown");
    setup_.settings_path = declare_parameter("settings_path", "");
    setup_.start_x_m = declare_parameter("start_x_m", 0.0);
    setup_.start_y_m = declare_parameter("start_y_m", 0.0);
    setup_.start_yaw_rad = declare_parameter("start_yaw_rad", 0.0);
    setup_publisher_ = create_publisher<SessionSetup>("/session/setup", rclcpp::QoS(1).transient_local());
    status_publisher_ = create_publisher<RecorderStatus>("/session/recorder", 5);
    timer_ = create_wall_timer(250ms, [this]() {report();});
  }

private:
  bool recorder_matches(const std::string & topic)
  {
    const auto subscribers = get_subscriptions_info_by_topic(topic);
    const auto publishers = get_publishers_info_by_topic(topic);
    return !publishers.empty() && std::all_of(
      publishers.begin(), publishers.end(), [&](const auto & publisher) {
        return std::any_of(subscribers.begin(), subscribers.end(), [&](const auto & subscriber) {
          return subscriber.node_name() == recorder_name_ &&
                 subscriber.topic_type() == publisher.topic_type() &&
                 rclcpp::qos_check_compatible(publisher.qos_profile(), subscriber.qos_profile()).
                 compatibility != rclcpp::QoSCompatibility::Error;
        });
      });
  }

  void report()
  {
    setup_.header.stamp = now();
    setup_publisher_->publish(setup_);
    RecorderStatus status;
    status.header.stamp = setup_.header.stamp;
    status.path = bag_path_;

    std::error_code error;
    if (now().nanoseconds() <= 0) {
      status.reason = "Recorder is waiting for the first /clock sample";
    } else if (!std::filesystem::is_directory(bag_path_, error)) {
      status.reason = "Recorder output directory unavailable";
    } else {
      const auto missing = std::find_if(
        required_topics_.begin(), required_topics_.end(),
        [this](const std::string & topic) {return !recorder_matches(topic);});
      status.ready = missing == required_topics_.end();
      status.reason = status.ready ? "Recorder subscriptions matched" : "Recorder waiting for " + *missing;
    }
    status_publisher_->publish(status);
  }

  std::string bag_path_;
  std::string recorder_name_;
  std::vector<std::string> required_topics_;
  SessionSetup setup_;
  rclcpp::Publisher<SessionSetup>::SharedPtr setup_publisher_;
  rclcpp::Publisher<RecorderStatus>::SharedPtr status_publisher_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::SessionMonitor>());
  rclcpp::shutdown();
  return 0;
}
