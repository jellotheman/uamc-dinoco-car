#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <stdexcept>
#include <string_view>

#include "diagnostic_updater/diagnostic_updater.hpp"
#include "diagnostic_updater/publisher.hpp"
#include "geometry_msgs/msg/twist_with_covariance_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/imu.hpp"
#include "uamc_interfaces/msg/wheel_encoder.hpp"

#include "sensor_bridge_core.hpp"

namespace uamc::sensor_bridge
{

/// The ROS side of the A3 bridge, without a serial port: it owns the SensorBridgeCore, publishes
/// /imu/data_raw, /wheel/twist and /wheel/encoder and reports /diagnostics (one "link" status,
/// one rate/freshness status per stream and the "gyro bias" status), all through the node it is
/// given. Whoever owns the port (SensorBridgeNode, or vehicle_link beside the A2 transport)
/// reports the link and feeds it lines; the engine has no opinion about where bytes come from.
/// Thread-safe: feed and the link calls may come from a reader thread while the diagnostic
/// tasks run on the node's executor.
class SensorBridgeEngine
{
public:
  /// Called once per published /wheel/encoder sample, after it was published, with the twist
  /// that came from the same frame (null when the frame carried no continuous rate) and the
  /// ROS stamp both messages got. Runs on the feeding thread, outside the core lock.
  using WheelObserver = std::function<void(
        const WheelEncoderOutput &, const WheelTwistOutput *, const rclcpp::Time &)>;

  /// `config` must already be valid (SensorBridgeCore validates it and throws).
  SensorBridgeEngine(rclcpp::Node & node, SensorBridgeConfig config);

  /// Set before the first feed; not synchronised afterwards.
  void set_wheel_observer(WheelObserver observer) {wheel_observer_ = std::move(observer);}

  void on_link_up(int64_t host_now_ns);
  void on_link_down(const std::string & error);
  /// Records why a link could not be opened, without touching the core (it was never up).
  void note_error(const std::string & error);
  void feed(std::string_view bytes, int64_t receipt_ns);

  /// Empty while the wheel stream is fresh; otherwise why it is not (link down, firmware
  /// refused, no sample within stale_timeout_ms). The same staleness rule as the diagnostics.
  std::string wheel_unavailable_reason() const;

  /// Samples dropped because no valid ROS stamp could be formed for them.
  uint64_t unstamped_samples() const {return unstamped_samples_;}

  const SensorBridgeConfig & config() const {return config_;}

private:
  void publish(const BridgeOutput & out);
  /// ROS time of a mapped steady-clock sample time; nullopt when it would precede the ROS
  /// epoch (ROS time not running yet) or lie in the future.
  std::optional<rclcpp::Time> to_ros_time(int64_t mapped_steady_ns) const;
  void report_link(diagnostic_updater::DiagnosticStatusWrapper & stat);
  void report_stream(diagnostic_updater::DiagnosticStatusWrapper & stat, bool imu);
  void report_gyro_bias(diagnostic_updater::DiagnosticStatusWrapper & stat);

  rclcpp::Node & node_;
  SensorBridgeConfig config_;

  mutable std::mutex mutex_;  // guards core_ and last_error_
  std::unique_ptr<SensorBridgeCore> core_;
  std::string last_error_;
  WheelObserver wheel_observer_;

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
};

int64_t steady_now_ns();

/// Declares a parameter that has no default: a missing or mistyped value throws
/// std::invalid_argument naming it. The physical profile is the single source of every value.
template<typename T>
T require_parameter(rclcpp::Node & node, const std::string & name)
{
  try {
    return node.declare_parameter<T>(name);
  } catch (const std::exception & error) {
    throw std::invalid_argument(
            "required parameter '" + name + "' is missing or has the wrong type (" +
            error.what() + ")");
  }
}

/// Declares and reads every bridge parameter (serial_device and serial_baud included), which is
/// the whole of the bridge's configuration; only the two frame ids have defaults. Not validated
/// beyond types and array sizes: SensorBridgeCore::validate does that. Shared by sensor_bridge
/// and vehicle_link so the two cannot drift apart.
SensorBridgeConfig declare_sensor_bridge_config(rclcpp::Node & node);

}  // namespace uamc::sensor_bridge
