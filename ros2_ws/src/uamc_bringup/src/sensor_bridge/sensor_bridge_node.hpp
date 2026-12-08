#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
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
/// /imu/data_raw, /wheel/twist, /wheel/encoder and /diagnostics.
/// Parameters are validated in the constructor, which throws
/// std::invalid_argument on a bad value.
class SensorBridgeNode : public rclcpp::Node
{
public:
  explicit SensorBridgeNode(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());
  ~SensorBridgeNode() override;

  /// Stops the reader thread and releases the serial port. Idempotent.
  void shutdown();

private:
  void reader_loop();
  /// Reads until the port fails or the node stops; returns the failure text.
  std::string read_port(physical_adapter::SerialPort & port);
  void process(const std::string & bytes, int64_t receipt_ns);
  void publish(const BridgeOutput & out);
  rclcpp::Time to_ros_time(int64_t mapped_steady_ns) const;
  void publish_diagnostics();
  void sleep_unless_stopped(std::chrono::milliseconds duration);

  SensorBridgeConfig config_;
  std::chrono::milliseconds reopen_interval_{1000};

  std::mutex mutex_;  // guards core_ and last_error_
  std::unique_ptr<SensorBridgeCore> core_;
  std::string last_error_;

  rclcpp::Publisher<sensor_msgs::msg::Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<geometry_msgs::msg::TwistWithCovarianceStamped>::SharedPtr twist_pub_;
  rclcpp::Publisher<uamc_interfaces::msg::WheelEncoder>::SharedPtr encoder_pub_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_pub_;
  rclcpp::TimerBase::SharedPtr diagnostics_timer_;

  // Previous diagnostics sample, for rates.
  int64_t previous_diag_ns_{0};
  uint64_t previous_imu_accepted_{0};
  uint64_t previous_wheel_accepted_{0};

  std::atomic<bool> stop_{false};
  std::thread reader_;
};

}  // namespace uamc::sensor_bridge
