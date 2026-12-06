#include "display_data.hpp"

namespace uamc
{
AuthorityDisplay to_display(const uamc_interfaces::msg::AuthorityStatus & msg)
{
  AuthorityDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.session_id = msg.session_id;
  out.arm_id = msg.arm_id;
  out.run_id = msg.run_id;
  out.revision = msg.revision;
  out.backend_session_id = msg.backend_session_id;
  out.ready = msg.ready;
  out.armed = msg.armed;
  out.permitted = msg.permitted;
  out.faulted = msg.faulted;
  out.reason = msg.reason;
  return out;
}

AuthorityDisplay to_display(const uamc_interfaces::msg::AuthorityStatusV2 & msg)
{
  AuthorityDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.session_id = msg.identity.session_id;
  out.arm_id = msg.identity.arm_id;
  out.run_id = msg.identity.run_id;
  out.revision = msg.revision;
  out.backend_session_id = msg.backend_session_id;
  out.ready = msg.ready;
  out.armed = msg.armed;
  out.permitted = msg.permitted;
  out.faulted = msg.faulted;
  out.reason = msg.reason;
  return out;
}

MissionDisplay to_display(const uamc_interfaces::msg::MissionStatus & msg)
{
  MissionDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.session_id = msg.session_id;
  out.arm_id = msg.arm_id;
  out.run_id = msg.run_id;
  out.task = msg.task;
  out.phase = msg.phase;
  out.reason = msg.reason;
  out.progress_m = msg.progress_m;
  out.outcome = msg.outcome;
  return out;
}

MissionDisplay to_display(const uamc_interfaces::msg::MissionStatusV2 & msg)
{
  MissionDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.session_id = msg.identity.session_id;
  out.arm_id = msg.identity.arm_id;
  out.run_id = msg.identity.run_id;
  out.task = msg.task;
  out.phase = msg.phase;
  out.reason = msg.reason;
  out.progress_m = msg.progress_m;
  out.outcome = msg.outcome;
  return out;
}

StoppingDisplay to_display(const uamc_interfaces::msg::StoppingAssessment & msg)
{
  StoppingDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.reason = msg.reason;
  return out;
}

StoppingDisplay to_display(const uamc_interfaces::msg::StoppingAssessmentV2 & msg)
{
  StoppingDisplay out;
  out.stamp_ns = stamp_to_ns(msg.header.stamp);
  out.reason = msg.reason;
  return out;
}

DriveRequestDisplay to_display(const uamc_interfaces::msg::DriveRequest & msg)
{
  DriveRequestDisplay out;
  out.stamp_ns = stamp_to_ns(msg.command.header.stamp);
  out.session_id = msg.session_id;
  out.arm_id = msg.arm_id;
  out.run_id = msg.run_id;
  out.speed_mps = static_cast<double>(msg.command.drive.speed);
  return out;
}

DriveRequestDisplay to_display(const uamc_interfaces::msg::DriveRequestV2 & msg)
{
  DriveRequestDisplay out;
  out.stamp_ns = stamp_to_ns(msg.command.header.stamp);
  out.session_id = msg.identity.session_id;
  out.arm_id = msg.identity.arm_id;
  out.run_id = msg.identity.run_id;
  out.speed_mps = static_cast<double>(msg.command.drive.speed);
  return out;
}

AuthorizedDriveDisplay to_display(const uamc_interfaces::msg::AuthorizedDrive & msg)
{
  AuthorizedDriveDisplay out;
  out.stamp_ns = stamp_to_ns(msg.command.header.stamp);
  out.session_id = msg.session_id;
  out.arm_id = msg.arm_id;
  out.run_id = msg.run_id;
  out.backend_session_id = msg.backend_session_id;
  out.speed_mps = static_cast<double>(msg.command.drive.speed);
  return out;
}

AuthorizedDriveDisplay to_display(const uamc_interfaces::msg::AuthorizedDriveV2 & msg)
{
  AuthorizedDriveDisplay out;
  out.stamp_ns = stamp_to_ns(msg.command.header.stamp);
  out.session_id = msg.identity.session_id;
  out.arm_id = msg.identity.arm_id;
  out.run_id = msg.identity.run_id;
  out.backend_session_id = msg.backend_session_id;
  out.speed_mps = static_cast<double>(msg.command.drive.speed);
  return out;
}
}  // namespace uamc
