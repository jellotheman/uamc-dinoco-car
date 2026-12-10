#include "esp32_protocol.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace uamc::physical_adapter
{
namespace
{

double normalize_channel(double value)
{
  if (!std::isfinite(value) || value < -1.0 || value > 1.0) {
    throw std::invalid_argument("normalized drive channel must be finite within [-1, 1]");
  }
  const double rounded = std::round(value * 1000.0) / 1000.0;
  return (rounded == 0.0) ? 0.0 : rounded;
}

bool parse_hex_u16(std::string_view hex, uint16_t & out)
{
  if (hex.size() != 4U) {
    return false;
  }
  uint16_t value = 0;
  for (char ch : hex) {
    uint16_t nibble = 0;
    if (ch >= '0' && ch <= '9') {
      nibble = static_cast<uint16_t>(ch - '0');
    } else if (ch >= 'A' && ch <= 'F') {
      nibble = static_cast<uint16_t>(10 + (ch - 'A'));
    } else {
      return false;
    }
    value = static_cast<uint16_t>((value << 4U) | nibble);
  }
  out = value;
  return true;
}

}  // namespace

std::string encode_drive_command(double steer, double throttle)
{
  const double s = normalize_channel(steer);
  const double t = normalize_channel(throttle);
  char buffer[32];
  const int written = std::snprintf(buffer, sizeof(buffer), "S,%.3f,%.3f\n", s, t);
  if (written <= 0 || static_cast<size_t>(written) >= sizeof(buffer)) {
    throw std::runtime_error("failed to format ESP32 drive command");
  }
  return std::string(buffer, static_cast<size_t>(written));
}

uint16_t crc16_ccitt_false(std::string_view data)
{
  uint16_t crc = 0xFFFF;
  for (char ch : data) {
    crc ^= static_cast<uint16_t>(static_cast<uint8_t>(ch)) << 8U;
    for (int bit = 0; bit < 8; ++bit) {
      crc = (crc & 0x8000U) ? static_cast<uint16_t>((crc << 1U) ^ 0x1021U)
                            : static_cast<uint16_t>(crc << 1U);
    }
  }
  return crc;
}

Esp32LineClassification classify_esp32_line(std::string_view raw_line)
{
  while (!raw_line.empty() && (raw_line.back() == '\n' || raw_line.back() == '\r')) {
    raw_line.remove_suffix(1);
  }

  if (raw_line == "READY,UAMC,2,DRIVE") {
    return {Esp32LineKind::ReadyDrive, std::string(raw_line)};
  }
  if (raw_line == "READY,UAMC,1,LEGACY_PWM") {
    return {Esp32LineKind::ReadyOldDrive, std::string(raw_line)};
  }
  if (raw_line == "READY,UAMC,1,SENSORS") {
    return {Esp32LineKind::ReadySensors, std::string(raw_line)};
  }
  if (raw_line.rfind("FAULT,UAMC,", 0) == 0) {
    return {Esp32LineKind::Fault, std::string(raw_line)};
  }
  if (raw_line.rfind("I1,", 0) == 0 || raw_line.rfind("W1,", 0) == 0) {
    const size_t last_comma = raw_line.rfind(',');
    if (last_comma == std::string_view::npos || last_comma <= 2U) {
      return {Esp32LineKind::TelemetryInvalid, std::string(raw_line)};
    }
    const std::string_view payload = raw_line.substr(0, last_comma);
    const std::string_view crc_hex = raw_line.substr(last_comma + 1);
    uint16_t expected_crc = 0;
    if (!parse_hex_u16(crc_hex, expected_crc)) {
      return {Esp32LineKind::TelemetryInvalid, std::string(raw_line)};
    }
    if (crc16_ccitt_false(payload) == expected_crc) {
      return {Esp32LineKind::TelemetryValid, std::string(raw_line)};
    }
    return {Esp32LineKind::TelemetryInvalid, std::string(raw_line)};
  }

  return {Esp32LineKind::Unknown, std::string(raw_line)};
}

bool is_incomplete_control_record(std::string_view partial_line)
{
  // A firmware control record is complete only once its newline is consumed;
  // any prefix, including a \r-carrying or fully-spelled banner without the
  // newline, inhibits TX. An empty buffer never inhibits.
  if (partial_line.empty()) {
    return false;
  }
  const auto matches_prefix = [](std::string_view text, std::string_view prefix) {
      if (text.size() <= prefix.size()) {
        return prefix.substr(0, text.size()) == text;
      }
      return text.substr(0, prefix.size()) == prefix;
    };
  return matches_prefix(partial_line, "READY,") || matches_prefix(partial_line, "FAULT,");
}

}  // namespace uamc::physical_adapter
