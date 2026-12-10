#include "physical_adapter_settings.hpp"

#include <chrono>
#include <cmath>
#include <stdexcept>
#include <utility>

namespace uamc::physical_adapter
{

PhysicalAdapterSettings declare_adapter_settings(
  rclcpp::Node & node, const std::string & serial_device, int64_t serial_baud)
{
  PhysicalAdapterConfig core_config;
  core_config.session_id = node.declare_parameter<std::string>("session_id", "");
  core_config.backend_session_id = node.declare_parameter<std::string>("backend_session_id", "");
  core_config.max_speed = node.declare_parameter<double>("max_speed", 0.24);
  core_config.max_steering = node.declare_parameter<double>("max_steering", 0.50);

  const int64_t command_timeout_ms = node.declare_parameter<int64_t>("command_timeout_ms", 150);
  const int64_t max_source_age_ms = node.declare_parameter<int64_t>("max_source_age_ms", 150);
  const int64_t future_tolerance_ms = node.declare_parameter<int64_t>("future_tolerance_ms", 10);
  const int64_t clock_stall_timeout_ms =
    node.declare_parameter<int64_t>("clock_stall_timeout_ms", 150);

  const int64_t handshake_timeout_ms =
    node.declare_parameter<int64_t>("handshake_timeout_ms", 5000);
  const int64_t write_timeout_ms = node.declare_parameter<int64_t>("write_timeout_ms", 50);
  const std::string calibration_file = node.declare_parameter<std::string>("calibration_file", "");
  const std::string status_topic =
    node.declare_parameter<std::string>("status_topic", "/physical/backend");

  if (core_config.session_id.empty() || core_config.backend_session_id.empty()) {
    throw std::invalid_argument("session_id and backend_session_id must be non-empty");
  }
  if (serial_device.empty()) {
    throw std::invalid_argument("serial_device must be non-empty");
  }
  if (serial_baud <= 0 || serial_baud > 4000000) {
    throw std::invalid_argument("serial_baud must be positive");
  }
  if (calibration_file.empty()) {
    throw std::invalid_argument("calibration_file must be non-empty");
  }
  if (status_topic.empty()) {
    throw std::invalid_argument("status_topic must be non-empty");
  }
  if (command_timeout_ms <= 0 || max_source_age_ms <= 0 || future_tolerance_ms < 0 ||
    clock_stall_timeout_ms <= 0 || handshake_timeout_ms <= 0 || write_timeout_ms <= 0)
  {
    throw std::invalid_argument("invalid timeout parameters");
  }
  if (!std::isfinite(core_config.max_speed) || !(core_config.max_speed > 0.0) ||
    !std::isfinite(core_config.max_steering) ||
    !(core_config.max_steering > 0.0 && core_config.max_steering < 1.5))
  {
    throw std::invalid_argument("invalid motion envelope");
  }

  core_config.command_timeout = std::chrono::milliseconds(command_timeout_ms);
  core_config.max_source_age = std::chrono::milliseconds(max_source_age_ms);
  core_config.future_tolerance = std::chrono::milliseconds(future_tolerance_ms);
  core_config.clock_stall_timeout = std::chrono::milliseconds(clock_stall_timeout_ms);

  // Load and strictly validate calibration before opening the serial device.
  ActuatorCalibration calibration = load_calibration_file(calibration_file);
  calibration.validate_caps(core_config.max_speed, core_config.max_steering);
  const MappedActuatorCommand neutral = calibration.neutral_command();

  SerialTransportConfig transport_config;
  transport_config.device = serial_device;
  transport_config.baud = static_cast<int>(serial_baud);
  transport_config.handshake_timeout = std::chrono::milliseconds(handshake_timeout_ms);
  transport_config.write_timeout = std::chrono::milliseconds(write_timeout_ms);
  transport_config.neutral_steering = neutral.steering;
  transport_config.neutral_throttle = neutral.throttle;

  return PhysicalAdapterSettings{
    std::move(core_config), std::move(calibration), std::move(transport_config), status_topic};
}

}  // namespace uamc::physical_adapter
