#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace uamc::physical_adapter
{

enum class Esp32LineKind
{
  ReadyDrive,
  ReadyOldDrive,  // READY,UAMC,1,LEGACY_PWM: the v1 drive build, without the handshake query
  ReadySensors,
  Fault,
  TelemetryValid,
  TelemetryInvalid,
  Unknown,
};

struct Esp32LineClassification
{
  Esp32LineKind kind{Esp32LineKind::Unknown};
  std::string detail;
};

/// The handshake query line. In DRIVE mode the firmware answers it by forcing neutral and
/// repeating its READY banner once its startup neutral is over. Only the handshake sends it.
inline constexpr std::string_view kHandshakeQuery = "Q\n";

std::string encode_drive_command(double steer, double throttle);
uint16_t crc16_ccitt_false(std::string_view data);
Esp32LineClassification classify_esp32_line(std::string_view raw_line);
bool is_incomplete_control_record(std::string_view partial_line);

}  // namespace uamc::physical_adapter
