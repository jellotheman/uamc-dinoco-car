#pragma once

#include <chrono>
#include <memory>
#include <mutex>
#include <optional>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "diagnostic_updater/publisher.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"

namespace uamc::bringup
{

/// Reports /scan freshness on /diagnostics through diagnostic_updater (1 Hz). The rplidar
/// driver goes silent instead of exiting when the sensor is unplugged, so silence is the
/// only symptom. Receipt age uses the steady clock at receipt, never the message stamp.
/// The status is a rate check (FrequencyStatus, floor 1 / stale_timeout_s) merged with a
/// receipt-age check that reacts within one timeout.
class ScanWatchdog : public rclcpp::Node
{
public:
  explicit ScanWatchdog(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

private:
  void report_age(diagnostic_updater::DiagnosticStatusWrapper & stat);

  double stale_timeout_s_;
  double min_rate_hz_;
  double max_rate_hz_{1.0e6};
  std::chrono::steady_clock::time_point started_;
  std::mutex mutex_;  // guards last_scan_
  std::optional<std::chrono::steady_clock::time_point> last_scan_;
  diagnostic_updater::Updater updater_;
  diagnostic_updater::FunctionDiagnosticTask age_task_;
  diagnostic_updater::HeaderlessTopicDiagnostic scan_topic_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
};

}  // namespace uamc::bringup
