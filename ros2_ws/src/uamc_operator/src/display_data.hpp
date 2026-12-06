#pragma once

#include <cstdint>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "uamc_interfaces/msg/authority_status.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/authorized_drive.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/mission_status.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"

namespace uamc
{
inline int64_t stamp_to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return static_cast<int64_t>(stamp.sec) * 1000000000LL +
    static_cast<int64_t>(stamp.nanosec);
}

struct AuthorityDisplay
{
  int64_t stamp_ns{};
  std::string session_id;
  std::string arm_id;
  std::string run_id;
  uint64_t revision{};
  std::string backend_session_id;
  bool ready{false};
  bool armed{false};
  bool permitted{false};
  bool faulted{false};
  std::string reason;
};

struct MissionDisplay
{
  int64_t stamp_ns{};
  std::string session_id;
  std::string arm_id;
  std::string run_id;
  std::string task;
  std::string phase;
  std::string reason;
  double progress_m{};
  uint8_t outcome{};
};

struct StoppingDisplay
{
  int64_t stamp_ns{};
  std::string reason;
};

struct DriveRequestDisplay
{
  int64_t stamp_ns{};
  std::string session_id;
  std::string arm_id;
  std::string run_id;
  double speed_mps{};
};

struct AuthorizedDriveDisplay
{
  int64_t stamp_ns{};
  std::string session_id;
  std::string arm_id;
  std::string run_id;
  std::string backend_session_id;
  double speed_mps{};
};

AuthorityDisplay to_display(const uamc_interfaces::msg::AuthorityStatus & msg);
AuthorityDisplay to_display(const uamc_interfaces::msg::AuthorityStatusV2 & msg);

MissionDisplay to_display(const uamc_interfaces::msg::MissionStatus & msg);
MissionDisplay to_display(const uamc_interfaces::msg::MissionStatusV2 & msg);

StoppingDisplay to_display(const uamc_interfaces::msg::StoppingAssessment & msg);
StoppingDisplay to_display(const uamc_interfaces::msg::StoppingAssessmentV2 & msg);

DriveRequestDisplay to_display(const uamc_interfaces::msg::DriveRequest & msg);
DriveRequestDisplay to_display(const uamc_interfaces::msg::DriveRequestV2 & msg);

AuthorizedDriveDisplay to_display(const uamc_interfaces::msg::AuthorizedDrive & msg);
AuthorizedDriveDisplay to_display(const uamc_interfaces::msg::AuthorizedDriveV2 & msg);
}  // namespace uamc
