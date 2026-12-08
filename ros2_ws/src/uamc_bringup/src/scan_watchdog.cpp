#include "scan_watchdog.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace uamc::bringup
{

using diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;

ScanWatchdog::ScanWatchdog(const rclcpp::NodeOptions & options)
: Node("scan_watchdog", options), started_(Clock::now())
{
  stale_timeout_s_ = declare_parameter<double>("stale_timeout_s", 1.0);
  if (!std::isfinite(stale_timeout_s_) || stale_timeout_s_ <= 0.0) {
    throw std::invalid_argument("stale_timeout_s must be positive and finite");
  }
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr) {last_scan_ = Clock::now();});
  diagnostics_pub_ =
    create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", rclcpp::QoS(10));
  timer_ = create_wall_timer(std::chrono::seconds(1), [this]() {publish_status();});
}

void ScanWatchdog::publish_status()
{
  const auto now = Clock::now();
  const double since_start = std::chrono::duration<double>(now - started_).count();
  DiagnosticStatus status;
  status.name = "scan_watchdog";
  status.hardware_id = "/scan";
  auto add = [&status](const std::string & key, const std::string & value) {
      diagnostic_msgs::msg::KeyValue kv;
      kv.key = key;
      kv.value = value;
      status.values.push_back(kv);
    };
  add("stale_timeout_s", std::to_string(stale_timeout_s_));
  if (last_scan_) {
    const double age = std::chrono::duration<double>(now - *last_scan_).count();
    add("scan_age_s", std::to_string(age));
    if (age > stale_timeout_s_) {
      status.level = DiagnosticStatus::ERROR;
      status.message = "scan stale: restart the sensors launch (driver goes silent on unplug)";
    } else {
      status.level = DiagnosticStatus::OK;
      status.message = "scan fresh";
    }
  } else {
    add("scan_age_s", "never");
    if (since_start > stale_timeout_s_) {
      status.level = DiagnosticStatus::ERROR;
      status.message = "no scan received";
    } else {
      status.level = DiagnosticStatus::WARN;
      status.message = "waiting for first scan";
    }
  }
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = get_clock()->now();
  array.status.push_back(status);
  diagnostics_pub_->publish(array);
}

}  // namespace uamc::bringup
