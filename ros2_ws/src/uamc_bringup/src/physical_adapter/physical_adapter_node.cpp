#include <chrono>
#include <cmath>
#include <cstdint>
#include <memory>
#include <mutex>
#include <stdexcept>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"

#include "actuator_calibration.hpp"
#include "physical_adapter_core.hpp"
#include "serial_transport.hpp"

namespace uamc::physical_adapter
{
namespace
{

using namespace std::chrono_literals;
using AuthorizedDrive = uamc_interfaces::msg::AuthorizedDriveV2;
using BackendStatus = uamc_interfaces::msg::BackendStatus;

}  // namespace

class PhysicalAdapterNode : public rclcpp::Node
{
public:
  PhysicalAdapterNode()
  : Node("physical_adapter")
  {
    PhysicalAdapterConfig core_config;
    core_config.session_id = declare_parameter<std::string>("session_id", "");
    core_config.backend_session_id = declare_parameter<std::string>("backend_session_id", "");
    core_config.max_speed = declare_parameter<double>("max_speed", 0.24);
    core_config.max_steering = declare_parameter<double>("max_steering", 0.50);

    const int64_t command_timeout_ms = declare_parameter<int64_t>("command_timeout_ms", 150);
    const int64_t max_source_age_ms = declare_parameter<int64_t>("max_source_age_ms", 150);
    const int64_t future_tolerance_ms = declare_parameter<int64_t>("future_tolerance_ms", 10);
    const int64_t clock_stall_timeout_ms =
      declare_parameter<int64_t>("clock_stall_timeout_ms", 150);

    const std::string serial_device = declare_parameter<std::string>("serial_device", "");
    const int64_t serial_baud = declare_parameter<int64_t>("serial_baud", 115200);
    const int64_t handshake_timeout_ms =
      declare_parameter<int64_t>("handshake_timeout_ms", 5000);
    const int64_t write_timeout_ms = declare_parameter<int64_t>("write_timeout_ms", 50);
    const std::string calibration_file = declare_parameter<std::string>("calibration_file", "");
    const std::string status_topic = declare_parameter<std::string>("status_topic", "/physical/backend");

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

    sink_ = std::make_unique<SerialTransport>(std::move(transport_config));
    core_ = std::make_unique<PhysicalAdapterCore>(
      std::move(core_config), std::move(calibration), *sink_);

    // Publish honest backend status only; never fabricate /feedback/motion.
    status_ = create_publisher<BackendStatus>(status_topic, rclcpp::QoS(5));
    commands_ = create_subscription<AuthorizedDrive>(
      "/drive/authorized", rclcpp::QoS(1),
      [this](AuthorizedDrive::ConstSharedPtr message) {receive(*message);});
    timer_ = create_wall_timer(20ms, [this]() {publish();});
  }

  ~PhysicalAdapterNode() override
  {
    shutdown();
  }

  void shutdown()
  {
    if (timer_) {
      timer_->cancel();
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (sink_) {
      sink_->close();
    }
  }

private:
  void receive(const AuthorizedDrive & message)
  {
    AuthorizedDriveInput input;
    input.session_id = message.identity.session_id;
    input.arm_id = message.identity.arm_id;
    input.run_id = message.identity.run_id;
    input.backend_session_id = message.backend_session_id;
    input.sequence = message.sequence;
    input.frame_id = message.command.header.frame_id;
    input.stamp_sec = message.command.header.stamp.sec;
    input.stamp_nanosec = message.command.header.stamp.nanosec;
    input.speed_mps = message.command.drive.speed;
    input.steering_angle_rad = message.command.drive.steering_angle;

    std::lock_guard<std::mutex> lock(mutex_);
    core_->on_authorized_drive(input, now().nanoseconds(), SteadyClock::now());
  }

  void publish()
  {
    const auto ros_now = now();
    AdapterBackendStatus adapter_status;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      adapter_status = core_->tick(ros_now.nanoseconds(), SteadyClock::now());
    }

    BackendStatus status;
    status.header.stamp = ros_now;
    status.backend_session_id = adapter_status.backend_session_id;
    status.ready = adapter_status.ready;
    status.reason = adapter_status.reason;
    status_->publish(status);
  }

  std::mutex mutex_;
  std::unique_ptr<SerialTransport> sink_;
  std::unique_ptr<PhysicalAdapterCore> core_;
  rclcpp::Publisher<BackendStatus>::SharedPtr status_;
  rclcpp::Subscription<AuthorizedDrive>::SharedPtr commands_;
  rclcpp::TimerBase::SharedPtr timer_;
};

}  // namespace uamc::physical_adapter

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<uamc::physical_adapter::PhysicalAdapterNode>();
  rclcpp::spin(node);
  node->shutdown();
  rclcpp::shutdown();
  return 0;
}
