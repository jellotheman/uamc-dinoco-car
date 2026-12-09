#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "diagnostic_updater/publisher.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "uamc_interfaces/msg/wheel_encoder.hpp"

#include "sensor_bridge_core.hpp"

namespace uamc::physical_adapter
{
class SerialPort;
}

namespace uamc::sensor_bridge
{

/// Owns the ESP32 serial port, feeds SensorBridgeCore and publishes
/// /imu/data_raw, /wheel/twist and /wheel/encoder. /diagnostics comes from
/// diagnostic_updater: one "link" status, one rate/freshness status per stream and a
/// "gyro bias" status for the standstill bias learner (which lives in SensorBridgeCore; the
/// node only publishes its corrected output and reports its state).
/// Every parameter except the two frame ids is required (no defaults: the physical profile
/// is the single source), and all are validated in the constructor, which throws
/// std::invalid_argument on a missing or bad value.
class SensorBridgeNode : public rclcpp::Node
{
public:
  explicit SensorBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SensorBridgeNode() override;

  /// Stops the reader thread and releases the serial port. Idempotent.
  void shutdown();

  /// Samples dropped because no valid ROS stamp could be formed for them (for example ROS
  /// time not yet running under use_sim_time).
  uint64_t unstamped_samples() const {return unstamped_samples_;}

private:
  template<typename T>
  T require(const std::string & name);

  void reader_loop();
  /// One open, read and close cycle of the serial port.
  void run_link();
  void report_reader_failure(const std::string & what);
  /// Reads until the port fails or the node stops; returns the failure text.
  std::string read_port(physical_adapter::SerialPort & port);
  void process(const std::string & bytes, int64_t receipt_ns);
  void publish(const BridgeOutput & out);
  /// ROS time of a mapped steady-clock sample time; nullopt when it would precede the ROS
  /// epoch (ROS time not running yet) or lie in the future.
  std::optional<rclcpp::Time> to_ros_time(int64_t mapped_steady_ns) const;
  void report_link(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void report_stream(
    diagnostic_updater::DiagnosticStatusWrapper & stat, bool imu);
  void report_gyro_bias(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void sleep_unless_stopped(std::chrono::milliseconds duration);

  SensorBridgeConfig config_;
  std::chrono::milliseconds reopen_interval_{1000};

  std::mutex mutex_;  // guards core_ and last_error_
  std::unique_ptr<SensorBridgeCore> core_;
  std::string last_error_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<uamc_interfaces::msg::WheelEncoder>::SharedPtr encoder_pub_;

  diagnostic_updater::Updater updater_;
  // Bounds for the rate check. Below the floor a stream is as good as stale; the ceiling only
  // exists to satisfy FrequencyStatusParam.
  double min_rate_hz_{0.0};
  double max_rate_hz_{1.0e6};
  diagnostic_updater::FunctionDiagnosticTask link_task_;
  diagnostic_updater::FunctionDiagnosticTask imu_task_;
  diagnostic_updater::FunctionDiagnosticTask wheel_task_;
  diagnostic_updater::FunctionDiagnosticTask gyro_bias_task_;
  // Ticked once per published sample, so rates and freshness follow what subscribers get.
  std::unique_ptr<diagnostic_updater::HeaderlessTopicDiagnostic> imu_topic_;
  std::unique_ptr<diagnostic_updater::HeaderlessTopicDiagnostic> wheel_topic_;
  std::atomic<uint64_t> unstamped_samples_{0};

  std::atomic<bool> stop_{false};
  std::thread reader_;
};

}  // namespace uamc::sensor_bridge
