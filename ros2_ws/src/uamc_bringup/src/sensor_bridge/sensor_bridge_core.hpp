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

/// Which firmware's banner the owner of the port expects. The stand-alone bridge reads either
/// firmware (the drive firmware, UAMC_ENABLE_DRIVE=1, streams the same telemetry; the bridge
/// never writes, so the firmware holds neutral through its watchdog). `vehicle_link` needs the
/// drive firmware: it also sends drive frames.
enum class ExpectedFirmware { Sensors, Drive };

/// Every value comes from the physical profile (physical_vehicle.yaml, through the launch's
/// session snapshot). Calibration-type values deliberately have no usable default: an
/// unset value is rejected by validate() instead of silently using a stale number.
struct SensorBridgeConfig
{
  std::string serial_device;
  int serial_baud{0};
  /// Not a profile value: fixed by the executable that owns the core. With Drive the
  /// DRIVE banner is the expected one, a SENSORS banner refuses, and data frames that
  /// arrive before any banner are discarded (see SensorBridgeCore). With Sensors both banners
  /// are accepted and frames need no banner.
  ExpectedFirmware expected_firmware{ExpectedFirmware::Sensors};
  std::string imu_frame_id{"imu_link"};
  std::string base_frame_id{"base_link"};
  /// +1 or -1: sign that makes positive linear.x mean the car rolls forward.
  int wheel_forward_sign{0};
  double wheel_m_per_count{0.0};
  /// 1-sigma white noise in sensor axes.
  std::array<double, 3> gyro_noise_sigma_rad_s{};
  std::array<double, 3> accel_noise_sigma_m_s2{};
  /// Per-axis gyro scale factor (true / measured) in sensor axes, applied after the bias is
  /// subtracted. No usable default: validate() rejects the unset zeros.
  std::array<double, 3> gyro_scale{};
  /// Wheel speed sigma = absolute + relative * |v|.
  double wheel_speed_sigma_mps{0.0};
  double wheel_speed_relative_sigma{-1.0};
  /// 1-sigma of the sideways speed measurement (vy = 0 at base_link) that accompanies every
  /// wheel speed. A rolling axle has no sideways speed; real tyres slip a little.
  double wheel_lateral_sigma_mps{0.0};
  int64_t stale_timeout_ms{0};
  int64_t max_line_bytes{0};
  /// Lines received this long after link-up are dropped (stale bytes from an earlier session).
  int64_t settle_ms{0};
  /// Standstill gyro bias learning (see SensorBridgeCore). No usable defaults: the physical
  /// profile's imu_bias group is the only source, and validate() rejects unset values even
  /// while learning is disabled.
  bool gyro_bias_enabled{false};
  /// Consecutive standstill wheel frames needed before a window may start.
  double gyro_bias_dwell_s{0.0};
  /// Length of one standstill window; its mean is one bias estimate.
  double gyro_bias_window_s{0.0};
  /// A gyro sample with any |component| at or above this is real rotation, not bias.
  double gyro_bias_rotation_guard_rad_s{0.0};
  /// Weight of a new window mean against the running bias, in (0, 1].
  double gyro_bias_blend{0.0};
  /// A wheel frame counts as standstill when |count delta| is at most this (encoder jitter at
  /// rest is one count). Zero is strict.
  int64_t gyro_bias_standstill_max_delta_counts{-1};
  /// ...and the counts summed over a learning window stay within this in magnitude (a slow roll
  /// under the per-frame limit adds up).
  int64_t gyro_bias_standstill_max_net_counts{-1};
  /// The newest wheel frame may be at most this old (ESP32 time) for an IMU sample to count as
  /// standstill. Much tighter than stale_timeout_ms.
  double gyro_bias_max_wheel_gap_s{0.0};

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
  /// Variance of the vy = 0 measurement that goes with this speed.
  double variance_y{0.0};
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

enum class FirmwareKind { Unknown, Sensors, Drive, PwmAttachFault };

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

/// State of the standstill gyro bias learner. `bias_rad_s` is in sensor axes and is
/// subtracted from every published gyro sample once `learned` is true. It is in raw sensor
/// units: the gyro scale is applied after the subtraction.
struct GyroBiasStatus
{
  bool enabled{false};
  bool learned{false};
  std::array<double, 3> bias_rad_s{};
  /// As of the newest usable IMU sample: wheel standstill held for the dwell time and the
  /// sample was inside the rotation guard.
  bool standstill{false};
  uint64_t windows_learned{0};
  /// Times the rotation guard vetoed learning while the wheel reported standstill. A
  /// continuous rotation counts once, not once per sample.
  uint64_t guard_rejections{0};
};

struct BridgeSnapshot
{
  bool link_up{false};
  bool refused{false};  // wrong firmware (or a PWM fault) seen; nothing is published
  bool mapper_ready{false};
  FirmwareKind firmware{FirmwareKind::Unknown};
  StreamStats imu;
  StreamStats wheel;
  uint64_t crc_rejects{0};
  uint64_t other_rejects{0};
  uint64_t overlong_lines{0};
  uint64_t banners{0};
  uint64_t refused_frames{0};
  /// Lines dropped inside the post-link-up settle window, and, with ExpectedFirmware::Drive,
  /// data frames that arrived before the first banner of a link.
  uint64_t settle_discarded{0};
  uint64_t resyncs{0};           // ESP32 clock leaps that restarted the clocks and baselines
  GyroBiasStatus gyro_bias;
};

/// ROS-free bridge logic: bytes and receipt times in, typed measurements out.
/// Receipt times are host steady-clock nanoseconds.
///
/// Gyro bias: while the car stands still the core averages the gyro over a window and
/// subtracts the learned bias from every published angular velocity (all three sensor axes),
/// then multiplies each axis by `gyro_scale` (the bias is learned in raw sensor units). Standstill is judged on ESP32 sample times, never on the
/// host clock, so IMU and wheel frames interleave as they were sampled. It needs
///  - wheel frames in state V, each the next sequence number, with |count delta| at most
///    `gyro_bias_standstill_max_delta_counts`, for at least `gyro_bias_dwell_s`, with the
///    newest wheel frame no older than `gyro_bias_max_wheel_gap_s`;
///  - the counts summed over the window within `gyro_bias_standstill_max_net_counts`;
///  - every gyro sample of the window below `gyro_bias_rotation_guard_rad_s` on every axis
///    (hand-pivoting the car can leave the encoder at zero).
/// Anything that breaks one of these restarts the dwell and discards the window in progress:
/// wheel motion, a non-V frame, a sequence gap, a wheel stream gap, a net-count breach and a
/// guard breach alike. So the slow tail of a turn that decays below the guard is waited out,
/// not learned. A full window of `gyro_bias_window_s` gives bias = mean for the first estimate
/// and bias += blend * (mean - bias) afterwards. A boot banner, link loss or clock resync keeps
/// the bias (it is a sensor property) but discards the window and the dwell. Until the first
/// estimate samples are published uncorrected.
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
  /// Wheel frame as evidence of standstill. `contiguous`: next sequence after the previous one.
  void note_wheel_for_bias(const WheelSample & s, bool contiguous);
  /// Learns from the sample, then subtracts the bias (if any) from `gyro` in place.
  void update_gyro_bias(int64_t esp32_us, std::array<double, 3> & gyro);
  void discard_bias_window();
  /// Discards the window and the dwell, keeping the learned bias.
  void reset_standstill();
  /// Keeps the run but starts the dwell afresh at `esp32_us` and discards the window.
  void restart_dwell(int64_t esp32_us);

  SensorBridgeConfig config_;
  TelemetryDecoder decoder_;
  ClockMapper mapper_;
  BridgeSnapshot snapshot_;
  std::string line_;
  bool discarding_{false};
  /// A banner arrived on this link. Data frames before it are discarded when the bridge
  /// expects the drive firmware (they may be stale bytes of an earlier session).
  bool banner_seen_{false};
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

  // Gyro bias learner, in ESP32 microseconds.
  int64_t bias_dwell_us_{0};
  int64_t bias_window_us_{0};
  int64_t wheel_gap_us_{0};
  bool still_run_{false};
  int64_t still_since_us_{0};
  int64_t last_wheel_us_{0};
  uint64_t window_samples_{0};
  int64_t window_start_us_{0};
  std::array<double, 3> window_sum_{};
  /// Wheel counts summed since the window opened.
  int64_t window_net_counts_{0};
  /// A rotation above the guard is under way and already counted.
  bool guard_episode_{false};
};

}  // namespace uamc::sensor_bridge
