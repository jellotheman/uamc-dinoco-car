#include "scan_watchdog.hpp"

#include <cmath>
#include <stdexcept>
#include <string>

namespace uamc::bringup
{

using diagnostic_msgs::msg::DiagnosticStatus;
using Clock = std::chrono::steady_clock;

namespace
{

double checked_timeout(rclcpp::Node & node)
{
  const double timeout = node.declare_parameter<double>("stale_timeout_s", 1.0);
  if (!std::isfinite(timeout) || timeout <= 0.0) {
    throw std::invalid_argument("stale_timeout_s must be positive and finite");
  }
  return timeout;
}

}  // namespace

ScanWatchdog::ScanWatchdog(const rclcpp::NodeOptions & options)
: Node("scan_watchdog", options),
  stale_timeout_s_(checked_timeout(*this)),
  min_rate_hz_(1.0 / stale_timeout_s_),
  started_(Clock::now()),
  updater_(this),
  age_task_("receipt age", [this](diagnostic_updater::DiagnosticStatusWrapper & stat) {
      report_age(stat);
    }),
  scan_topic_(
    "scan", updater_, diagnostic_updater::FrequencyStatusParam(&min_rate_hz_, &max_rate_hz_))
{
  updater_.setHardwareID("/scan");
  scan_topic_.addTask(&age_task_);
  scan_sub_ = create_subscription<sensor_msgs::msg::LaserScan>(
    "/scan", rclcpp::SensorDataQoS(),
    [this](sensor_msgs::msg::LaserScan::ConstSharedPtr) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        last_scan_ = Clock::now();
      }
      scan_topic_.tick();
    });
}

void ScanWatchdog::report_age(diagnostic_updater::DiagnosticStatusWrapper & stat)
{
  const auto now = Clock::now();
  std::optional<Clock::time_point> last;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    last = last_scan_;
  }
  stat.add("stale_timeout_s", stale_timeout_s_);
  if (last) {
    const double age = std::chrono::duration<double>(now - *last).count();
    stat.add("scan_receipt_age_s", age);
    if (age > stale_timeout_s_) {
      stat.summary(
        DiagnosticStatus::ERROR,
        "scan stale: restart the sensors launch (driver goes silent on unplug)");
    } else {
      stat.summary(DiagnosticStatus::OK, "scan fresh");
    }
  } else {
    stat.add("scan_receipt_age_s", "never");
    if (std::chrono::duration<double>(now - started_).count() > stale_timeout_s_) {
      stat.summary(DiagnosticStatus::ERROR, "no scan received");
    } else {
      stat.summary(DiagnosticStatus::WARN, "waiting for first scan");
    }
  }
}

}  // namespace uamc::bringup
