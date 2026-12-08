#include "telemetry_decoder.hpp"

#include <cctype>
#include <cmath>
#include <string>
#include <vector>

#include "esp32_protocol.hpp"

namespace uamc::sensor_bridge
{
namespace
{

constexpr int64_t kMaxSequence = 0xFFFFFFFFLL;
constexpr int64_t kMaxWheelGapUs = 30'000;
constexpr int kCountsPerRev = 4096;
constexpr double kTau = 6.283185307179586476925286766559;

struct ParseError
{
  Rejected::Reason reason;
};

// Decimal integer with optional sign; rejects anything else (and overflow).
bool parse_int(std::string_view s, int64_t & out)
{
  size_t i = 0;
  bool neg = false;
  if (i < s.size() && (s[i] == '-' || s[i] == '+')) {
    neg = s[i] == '-';
    ++i;
  }
  if (i == s.size() || s.size() - i > 18) {
    return false;
  }
  int64_t v = 0;
  for (; i < s.size(); ++i) {
    if (s[i] < '0' || s[i] > '9') {
      return false;
    }
    v = v * 10 + (s[i] - '0');
  }
  out = neg ? -v : v;
  return true;
}

std::vector<std::string_view> split(std::string_view s)
{
  std::vector<std::string_view> parts;
  size_t start = 0;
  for (;;) {
    const size_t comma = s.find(',', start);
    if (comma == std::string_view::npos) {
      parts.push_back(s.substr(start));
      return parts;
    }
    parts.push_back(s.substr(start, comma - start));
    start = comma + 1;
  }
}

bool parse_hex4(std::string_view s, uint16_t & out)
{
  if (s.size() != 4) {
    return false;
  }
  unsigned v = 0;
  for (char c : s) {
    if (!std::isxdigit(static_cast<unsigned char>(c))) {
      return false;
    }
    v = v * 16 + (std::isdigit(static_cast<unsigned char>(c)) ? c - '0' : std::tolower(c) - 'a' + 10);
  }
  out = static_cast<uint16_t>(v);
  return true;
}

bool all_ascii(std::string_view s)
{
  for (char c : s) {
    if (static_cast<unsigned char>(c) > 0x7F) {
      return false;
    }
  }
  return true;
}

}  // namespace

DecodeResult TelemetryDecoder::decode(std::string_view line, int64_t host_receipt_ns)
{
  while (!line.empty() && (line.back() == '\n' || line.back() == '\r')) {
    line.remove_suffix(1);
  }
  auto banner = [&](BannerEvent::Kind kind) -> DecodeResult {
      previous_wheel_.reset();
      return BannerEvent{kind, host_receipt_ns};
    };
  if (line == "READY,UAMC,1,SENSORS") {
    return banner(BannerEvent::Kind::Sensors);
  }
  if (line == "READY,UAMC,1,LEGACY_PWM") {
    return banner(BannerEvent::Kind::LegacyPwm);
  }
  if (line == "FAULT,UAMC,1,PWM_ATTACH") {
    return banner(BannerEvent::Kind::PwmAttachFault);
  }
  if (line.substr(0, 3) != "I1," && line.substr(0, 3) != "W1,") {
    return Ignored{};  // ESP32 ROM boot text shares the port.
  }

  using Reason = Rejected::Reason;
  auto reject = [&](Reason reason) -> DecodeResult {
      previous_wheel_.reset();
      return Rejected{reason, host_receipt_ns};
    };

  const size_t last_comma = line.rfind(',');
  const std::string_view payload = line.substr(0, last_comma);
  uint16_t crc = 0;
  if (!parse_hex4(line.substr(last_comma + 1), crc) ||
    crc != uamc::physical_adapter::crc16_ccitt_false(payload))
  {
    return reject(Reason::BadCrc);
  }
  if (!all_ascii(payload)) {
    return reject(Reason::BadHeader);
  }

  const auto parts = split(payload);
  int64_t sequence = 0, sample_us = 0;
  if (parts.size() < 3 || !parse_int(parts[1], sequence) || !parse_int(parts[2], sample_us) ||
    sequence < 0 || sequence > kMaxSequence || sample_us < 0)
  {
    return reject(Reason::BadHeader);
  }
  const std::vector<std::string_view> fields(parts.begin() + 3, parts.end());

  if (parts[0] == "I1") {
    int64_t v[7];
    if (fields.size() != 7) {
      return reject(Reason::BadFields);
    }
    for (size_t i = 0; i < 7; ++i) {
      if (!parse_int(fields[i], v[i])) {
        return reject(Reason::BadFields);
      }
    }
    for (size_t i = 1; i < 7; ++i) {
      if (v[i] < -32768 || v[i] > 32767) {
        return reject(Reason::BadFields);
      }
    }
    if (v[0] != 0 && v[0] != 1) {
      return reject(Reason::BadFields);
    }
    ImuSample imu;
    imu.sequence = static_cast<uint32_t>(sequence);
    imu.esp32_us = sample_us;
    imu.host_receipt_ns = host_receipt_ns;
    imu.valid = v[0] == 1;
    if (imu.valid) {
      imu.accel_m_s2 = std::array<double, 3>{v[1] / 100.0, v[2] / 100.0, v[3] / 100.0};
      imu.gyro_rad_s = std::array<double, 3>{v[4] / 900.0, v[5] / 900.0, v[6] / 900.0};
    }
    return imu;
  }

  // W1
  int64_t status = 0, angle = 0, delta = 0;
  if (fields.size() != 4 || fields[0].size() != 1 || !parse_int(fields[1], status) ||
    !parse_int(fields[2], angle) || !parse_int(fields[3], delta))
  {
    return reject(Reason::BadFields);
  }
  const char state = fields[0][0];
  if (state == 'E') {
    if (status != -1 || angle != -1 || delta != 0) {
      return reject(Reason::BadFields);
    }
  } else if (
    (state != 'M' && state != 'B' && state != 'V') || status < 0 || status > 0x38 ||
    status % 8 != 0 || (status == 0x20) != (state == 'B' || state == 'V') || angle < 0 ||
    angle >= kCountsPerRev || delta <= -2048 || delta >= 2048 || (state != 'V' && delta != 0))
  {
    return reject(Reason::BadFields);
  }

  std::optional<double> rate;
  if (state == 'V' && previous_wheel_) {
    const int64_t dt_us = sample_us - previous_wheel_->esp32_us;
    const uint32_t expected = static_cast<uint32_t>(previous_wheel_->sequence + 1u);
    if (static_cast<uint32_t>(sequence) == expected && dt_us > 0 && dt_us <= kMaxWheelGapUs) {
      const int64_t sum = previous_wheel_->angle + delta;
      if (((sum % kCountsPerRev) + kCountsPerRev) % kCountsPerRev != angle) {
        return reject(Reason::WheelDeltaMismatch);
      }
      rate = static_cast<double>(delta) * kTau * 1e6 / (kCountsPerRev * static_cast<double>(dt_us));
    }
  }
  if (state == 'B' || state == 'V') {
    previous_wheel_ = PreviousWheel{static_cast<uint32_t>(sequence), sample_us, static_cast<int>(angle)};
  } else {
    previous_wheel_.reset();
  }

  WheelSample w;
  w.sequence = static_cast<uint32_t>(sequence);
  w.esp32_us = sample_us;
  w.host_receipt_ns = host_receipt_ns;
  w.state = state;
  if (status >= 0) {
    w.magnet_status = static_cast<int>(status);
  }
  if (angle >= 0) {
    w.raw_counts = static_cast<int>(angle);
  }
  if (state == 'V') {
    w.delta_counts = static_cast<int>(delta);
  }
  w.shaft_rad_s = rate;
  return w;
}

}  // namespace uamc::sensor_bridge
