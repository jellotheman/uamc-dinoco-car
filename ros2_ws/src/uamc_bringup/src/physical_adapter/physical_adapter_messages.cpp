#include "physical_adapter_messages.hpp"

namespace uamc::physical_adapter
{

AuthorizedDriveInput to_adapter_input(const uamc_interfaces::msg::AuthorizedDriveV2 & message)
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
  return input;
}

uamc_interfaces::msg::BackendStatus to_backend_status(
  const AdapterBackendStatus & status, const rclcpp::Time & stamp)
{
  uamc_interfaces::msg::BackendStatus message;
  message.header.stamp = stamp;
  message.backend_session_id = status.backend_session_id;
  message.ready = status.ready;
  message.reason = status.reason;
  return message;
}

}  // namespace uamc::physical_adapter
