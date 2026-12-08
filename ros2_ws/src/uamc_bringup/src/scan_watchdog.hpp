#pragma once

#include <chrono>
#include <optional>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace uamc::bringup
{

/// Publishes the age of the newest /scan on /diagnostics at 1 Hz. The rplidar driver goes
/// silent instead of exiting when the sensor is unplugged, so silence is the only symptom.
/// Age uses the steady clock at receipt, never the message stamp.
class ScanWatchdog : public rclcpp::Node
{
public:
  explicit ScanWatchdog(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void publish_status();

  double stale_timeout_s_;
  std::chrono::steady_clock::time_point started_;
  std::optional<std::chrono::steady_clock::time_point> last_scan_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uamc::bringup
