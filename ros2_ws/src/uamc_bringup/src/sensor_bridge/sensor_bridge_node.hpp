#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <memory>
#include <string>
#include <thread>

#include "rclcpp/rclcpp.hpp"

#include "sensor_bridge_engine.hpp"

namespace uamc::physical_adapter
{
class SerialPort;
}

namespace uamc::sensor_bridge
{

/// Owns the ESP32 serial port (sensors-only or drive firmware; it never writes) and feeds a SensorBridgeEngine, which
/// publishes /imu/data_raw, /wheel/twist, /wheel/encoder and /diagnostics (see the engine).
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
  uint64_t unstamped_samples() const {return engine_->unstamped_samples();}

private:
  void reader_loop();
  /// One open, read and close cycle of the serial port.
  void run_link();
  void report_reader_failure(const std::string & what);
  /// Reads until the port fails or the node stops; returns the failure text.
  std::string read_port(physical_adapter::SerialPort & port);
  void sleep_unless_stopped(std::chrono::milliseconds duration);

  SensorBridgeConfig config_;
  std::chrono::milliseconds reopen_interval_{1000};
  std::unique_ptr<SensorBridgeEngine> engine_;

  std::atomic<bool> stop_{false};
  std::thread reader_;
};

}  // namespace uamc::sensor_bridge
