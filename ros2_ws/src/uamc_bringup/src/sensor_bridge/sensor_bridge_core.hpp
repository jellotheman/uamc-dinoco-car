#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <string_view>
#include <vector>

#include "clock_mapper.hpp"
#include "telemetry_decoder.hpp"

namespace uamc::sensor_bridge
{

/// Every value comes from the physical profile (physical_vehicle.yaml, through the launch's
/// session snapshot). Calibration-type values deliberately have no usable default: an
/// unset value is rejected by validate() instead of silently using a stale number.
struct SensorBridgeConfig
{
  std::string serial_device;
  int serial_baud{0};
  std::string imu_frame_id{"imu_link"};
  std::string base_frame_id{"base_link"};
  /// +1 or -1: sign that makes positive linear.x mean the car rolls forward.
  int wheel_forward_sign{0};
  double wheel_m_per_count{0.0};
  /// 1-sigma white noise in sensor axes.
  std::array<double, 3> gyro_noise_sigma_rad_s{};
  std::array<double, 3> accel_noise_sigma_m_s2{};
  /// Wheel speed sigma = absolute + relative * |v|.
  double wheel_speed_sigma_mps{0.0};
  double wheel_speed_relative_sigma{-1.0};
  int64_t stale_timeout_ms{0};
  int64_t max_line_bytes{0};
  /// Lines received this long after link-up are dropped (stale bytes from an earlier session).
  int64_t settle_ms{0};

  /// Throws std::invalid_argument on any bad value.
  void validate() const;
};

struct ImuOutput
{
  int64_t stamp_steady_ns{0};  // mapped sample time on the host steady clock
  std::array<double, 3> accel_m_s2{};
  std::array<double, 3> gyro_rad_s{};
};

struct WheelTwistOutput
{
  int64_t stamp_steady_ns{0};
  double linear_x_mps{0.0};
  double variance_x{0.0};
};

/// Values equal the WheelEncoder.msg STATE_* constants.
enum class WheelState : uint8_t { Error = 0, MissingMagnet = 1, Baseline = 2, Valid = 3 };

/// Every optional measurement has an explicit *_valid flag; its value is 0 when absent.
struct WheelEncoderOutput
{
  int64_t stamp_steady_ns{0};
  uint32_t sequence{0};
  WheelState state{WheelState::Error};
  bool magnet_status_valid{false};
  int magnet_status{0};
  bool raw_counts_valid{false};
  int raw_counts{0};
  bool delta_valid{false};
  int delta_counts{0};
  bool rate_valid{false};
  double shaft_rad_s{0.0};
};

struct BridgeOutput
{
  std::vector<ImuOutput> imu;
  std::vector<WheelTwistOutput> twist;
  std::vector<WheelEncoderOutput> encoder;
  /// Error messages the node should log.
  std::vector<std::string> errors;
};

enum class FirmwareKind { Unknown, Sensors, LegacyPwm, PwmAttachFault };

struct StreamStats
{
  uint64_t accepted{0};   // frames that passed decoding
  uint64_t published{0};  // samples handed out for publication (valid and stamped)
  uint64_t sequence_gaps{0};
  uint64_t missing_frames{0};
  /// Receipt time of the newest published sample; -1: never. Freshness keys off this, not
  /// off accepted frames, so a stream of invalid frames still reads as stale.
  int64_t last_published_receipt_ns{-1};
};

struct BridgeSnapshot
{
  bool link_up{false};
  bool refused{false};  // legacy-PWM firmware seen; nothing is published
  bool mapper_ready{false};
  FirmwareKind firmware{FirmwareKind::Unknown};
  StreamStats imu;
  StreamStats wheel;
  uint64_t crc_rejects{0};
  uint64_t other_rejects{0};
  uint64_t overlong_lines{0};
  uint64_t banners{0};
  uint64_t refused_frames{0};
  uint64_t settle_discarded{0};  // lines dropped inside the post-link-up settle window
  uint64_t resyncs{0};           // ESP32 clock leaps that restarted the clocks and baselines
};

/// ROS-free bridge logic: bytes and receipt times in, typed measurements out.
/// Receipt times are host steady-clock nanoseconds.
class SensorBridgeCore
{
public:
  explicit SensorBridgeCore(SensorBridgeConfig config, ClockMapperConfig clock = {});

  const SensorBridgeConfig & config() const {return config_;}

  /// Feed serial bytes; `host_receipt_ns` stamps every line completed by them.
  BridgeOutput feed(std::string_view bytes, int64_t host_receipt_ns);

  /// `host_now_ns`: steady time at which the port opened; starts the settle window.
  void on_link_up(int64_t host_now_ns);
  /// Drops framing, decoder and clock state; the next stream starts afresh.
  void on_link_down();

  BridgeSnapshot snapshot() const {return snapshot_;}
  /// True when the link is down or the stream has not published a sample within
  /// stale_timeout_ms.
  bool stream_stale(const StreamStats & stream, int64_t now_ns) const;

private:
  void handle_line(std::string_view line, int64_t receipt_ns, BridgeOutput & out);
  void handle_imu(const ImuSample & s, int64_t receipt_ns, BridgeOutput & out);
  void handle_wheel(const WheelSample & s, int64_t receipt_ns, BridgeOutput & out);
  /// True (after restarting clock and baselines) when the ESP32 clock leapt forward.
  void check_resync(int64_t esp32_us);
  void count_sequence(StreamStats & stream, uint32_t sequence, bool & have_prev, uint32_t & prev);

  SensorBridgeConfig config_;
  TelemetryDecoder decoder_;
  ClockMapper mapper_;
  BridgeSnapshot snapshot_;
  std::string line_;
  bool discarding_{false};
  /// True from link-up until the first complete line has been handled.
  bool first_line_pending_{false};
  int64_t settle_until_ns_{-1};
  int64_t resync_threshold_ns_{0};
  bool have_esp32_us_{false};
  int64_t last_esp32_us_{0};
  bool have_imu_seq_{false};
  bool have_wheel_seq_{false};
  uint32_t imu_seq_{0};
  uint32_t wheel_seq_{0};
};

}  // namespace uamc::sensor_bridge
