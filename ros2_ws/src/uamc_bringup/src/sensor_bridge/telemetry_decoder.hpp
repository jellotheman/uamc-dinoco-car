#pragma once

#include <array>
#include <cstdint>
#include <optional>
#include <string_view>
#include <variant>

namespace uamc::sensor_bridge
{

/// IMU frame `I1,seq,us,valid,ax,ay,az,gx,gy,gz,CRC`. Values are absent (never
/// zero) when the BNO055 reported the sample invalid.
struct ImuSample
{
  uint32_t sequence{0};
  int64_t esp32_us{0};
  int64_t host_receipt_ns{0};
  bool valid{false};
  std::optional<std::array<double, 3>> accel_m_s2;  // includes gravity
  std::optional<std::array<double, 3>> gyro_rad_s;
};

/// Wheel frame `W1,seq,us,state,status,angle,delta,CRC`. `state` is one of
/// E (sensor error), M (no magnet), B (baseline) or V (valid delta).
struct WheelSample
{
  uint32_t sequence{0};
  int64_t esp32_us{0};
  int64_t host_receipt_ns{0};
  char state{'E'};
  std::optional<int> magnet_status;
  std::optional<int> raw_counts;
  std::optional<int> delta_counts;  // present only in state V
  /// Present only for state V directly after a B/V frame with the next
  /// sequence number and 0 < dt <= 30 ms (the capture.py rule).
  std::optional<double> shaft_rad_s;
};

struct BannerEvent
{
  enum class Kind { Sensors, LegacyPwm, PwmAttachFault };
  Kind kind{Kind::Sensors};
  int64_t host_receipt_ns{0};
};

/// A frame that was recognised but is unusable. The wheel baseline is cleared.
struct Rejected
{
  enum class Reason { BadCrc, BadHeader, BadFields, WheelDeltaMismatch };
  Reason reason{Reason::BadFields};
  int64_t host_receipt_ns{0};
};

/// Not telemetry (for example ESP32 ROM boot text). Baselines are untouched.
struct Ignored
{
};

using DecodeResult = std::variant<Ignored, ImuSample, WheelSample, BannerEvent, Rejected>;

/// Line decoder with the same validity and rate rules as
/// uamc_firmware/capture.py `Decoder`. The only state is the previous wheel
/// sample used for shaft-rate continuity. esp32_us is the controller's 64-bit
/// microsecond clock and does not wrap; a non-increasing value simply
/// suppresses the rate (the clock mapper handles the reset).
class TelemetryDecoder
{
public:
  /// `line` is one complete serial line; a trailing CR/LF is accepted.
  DecodeResult decode(std::string_view line, int64_t host_receipt_ns);

  /// Drop the wheel baseline, e.g. after the framer discarded an overlong line.
  void reset_baseline() { previous_wheel_.reset(); }

private:
  struct PreviousWheel
  {
    uint32_t sequence;
    int64_t esp32_us;
    int angle;
  };
  std::optional<PreviousWheel> previous_wheel_;
};

}  // namespace uamc::sensor_bridge
