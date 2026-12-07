#pragma once

#include <cstdint>
#include <string>
#include <string_view>

namespace uamc::physical_adapter
{

enum class Esp32LineKind
{
  ReadyLegacyPwm,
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

std::string encode_drive_command(double steer, double throttle);
uint16_t crc16_ccitt_false(std::string_view data);
Esp32LineClassification classify_esp32_line(std::string_view raw_line);
bool is_incomplete_control_record(std::string_view partial_line);

}  // namespace uamc::physical_adapter
