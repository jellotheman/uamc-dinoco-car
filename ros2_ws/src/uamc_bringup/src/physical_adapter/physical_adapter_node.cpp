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
#include "physical_adapter_settings.hpp"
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
    const std::string serial_device = declare_parameter<std::string>("serial_device", "");
    const int64_t serial_baud = declare_parameter<int64_t>("serial_baud", 115200);
    // Declares and validates every other parameter and loads the calibration, all before the
    // serial device is opened.
    PhysicalAdapterSettings settings = declare_adapter_settings(*this, serial_device, serial_baud);

    sink_ = std::make_unique<SerialTransport>(std::move(settings.transport));
    core_ = std::make_unique<PhysicalAdapterCore>(
      std::move(settings.core), std::move(settings.calibration), *sink_);

    // Publish honest backend status only; never fabricate /feedback/motion.
    status_ = create_publisher<BackendStatus>(settings.status_topic, rclcpp::QoS(5));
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
