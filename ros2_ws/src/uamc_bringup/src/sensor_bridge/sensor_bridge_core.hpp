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

struct SensorBridgeConfig
{
  std::string serial_device;
  int serial_baud{115200};
  std::string imu_frame_id{"imu_link"};
  std::string base_frame_id{"base_link"};
  /// +1 or -1: sign that makes positive linear.x mean the car rolls forward.
  int wheel_forward_sign{-1};
  double wheel_m_per_count{1.4551e-5};
  /// The decoder's shaft rate assumes the AS5600's 4096 counts per turn.
  int wheel_counts_per_turn{4096};
  /// 1-sigma white noise in sensor axes (commissioning Recording A).
  std::array<double, 3> gyro_noise_sigma_rad_s{0.0013, 0.0015, 0.0011};
  std::array<double, 3> accel_noise_sigma_m_s2{0.014, 0.020, 0.023};
  /// Wheel speed sigma = absolute + relative * |v|. The relative term covers
  /// the 0.76 % to 2.9 % calibration spread between pushes.
  double wheel_speed_sigma_mps{0.01};
  double wheel_speed_relative_sigma{0.03};
  int64_t stale_timeout_ms{500};
  int64_t max_line_bytes{128};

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

struct WheelEncoderOutput
{
  int64_t stamp_steady_ns{0};
  uint32_t sequence{0};
  char state{'E'};
  int magnet_status{-1};
  int raw_counts{-1};
  int delta_counts{0};
  bool delta_valid{false};
  bool rate_valid{false};
  double shaft_rad_s{0.0};
  uint32_t sequence_gaps{0};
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
  uint64_t accepted{0};
  uint64_t published{0};
  uint64_t sequence_gaps{0};
  uint64_t missing_frames{0};
  int64_t last_receipt_ns{-1};  // -1: never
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
};

/// ROS-free bridge logic: bytes and receipt times in, typed measurements out.
/// Receipt times are host steady-clock nanoseconds.
class SensorBridgeCore
{
public:
  explicit SensorBridgeCore(SensorBridgeConfig config);

  const SensorBridgeConfig & config() const {return config_;}

  /// Feed serial bytes; `host_receipt_ns` stamps every line completed by them.
  BridgeOutput feed(std::string_view bytes, int64_t host_receipt_ns);

  void on_link_up();
  /// Drops framing, decoder and clock state; the next stream starts afresh.
  void on_link_down();

  BridgeSnapshot snapshot() const {return snapshot_;}
  /// True when the link is down or the stream has not produced an accepted
  /// frame within stale_timeout_ms.
  bool stream_stale(const StreamStats & stream, int64_t now_ns) const;

private:
  void handle_line(std::string_view line, int64_t receipt_ns, BridgeOutput & out);
  void handle_imu(const ImuSample & s, int64_t receipt_ns, BridgeOutput & out);
  void handle_wheel(const WheelSample & s, int64_t receipt_ns, BridgeOutput & out);
  void count_sequence(StreamStats & stream, uint32_t sequence, bool & have_prev, uint32_t & prev);

  SensorBridgeConfig config_;
  TelemetryDecoder decoder_;
  ClockMapper mapper_;
  BridgeSnapshot snapshot_;
  std::string line_;
  bool discarding_{false};
  bool have_imu_seq_{false};
  bool have_wheel_seq_{false};
  uint32_t imu_seq_{0};
  uint32_t wheel_seq_{0};
};

}  // namespace uamc::sensor_bridge
