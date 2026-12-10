#include "sensor_bridge_core.hpp"

#include <cmath>
#include <cstdlib>
#include <stdexcept>

namespace uamc::sensor_bridge
{
namespace
{

constexpr double kTau = 6.283185307179586476925286766559;
constexpr int64_t kNsPerMs = 1'000'000;
/// The AS5600 resolves 12 bits; the decoder's shaft rate assumes the same.
constexpr double kCountsPerTurn = 4096.0;
/// Sanity caps for the bias learner's settings; a guard this large would disable it.
constexpr double kMaxBiasSeconds = 600.0;
/// Sanity range for the gyro scale factor; a value outside it is a typo, not a calibration.
constexpr double kMinGyroScale = 0.8;
constexpr double kMaxGyroScale = 1.25;
constexpr double kMaxRotationGuard = 1.0;
/// Standstill tolerance caps: more counts than this per frame or per window is rolling.
constexpr int64_t kMaxStandstillDeltaCounts = 10;
constexpr int64_t kMaxStandstillNetCounts = 100;
constexpr double kMaxWheelGapSeconds = 1.0;

bool positive_finite(double v)
{
  return std::isfinite(v) && v > 0.0;
}

WheelState wheel_state(char decoded)
{
  switch (decoded) {
    case 'M': return WheelState::MissingMagnet;
    case 'B': return WheelState::Baseline;
    case 'V': return WheelState::Valid;
    default: return WheelState::Error;  // 'E'
  }
}

bool is_banner_line(std::string_view line)
{
  return line.substr(0, 6) == "READY," || line.substr(0, 6) == "FAULT,";
}

}  // namespace

void SensorBridgeConfig::validate() const
{
  auto fail = [](const char * what) {throw std::invalid_argument(what);};
  if (serial_device.empty()) {
    fail("serial_device must be non-empty");
  }
  if (serial_baud <= 0 || serial_baud > 4000000) {
    fail("serial_baud must be positive");
  }
  if (imu_frame_id.empty() || base_frame_id.empty()) {
    fail("imu_frame_id and base_frame_id must be non-empty");
  }
  if (wheel_forward_sign != 1 && wheel_forward_sign != -1) {
    fail("wheel_forward_sign must be +1 or -1");
  }
  if (!positive_finite(wheel_m_per_count) || wheel_m_per_count > 1.0) {
    fail("wheel_m_per_count must be finite, positive and at most 1 m");
  }
  for (double s : gyro_noise_sigma_rad_s) {
    if (!positive_finite(s)) {
      fail("gyro noise sigmas must be finite and positive");
    }
  }
  for (double s : gyro_scale) {
    if (!std::isfinite(s) || s < kMinGyroScale || s > kMaxGyroScale) {
      fail("gyro_scale entries must be finite and in [0.8, 1.25]");
    }
  }
  for (double s : accel_noise_sigma_m_s2) {
    if (!positive_finite(s)) {
      fail("accel noise sigmas must be finite and positive");
    }
  }
  if (!positive_finite(wheel_speed_sigma_mps)) {
    fail("wheel_speed_sigma_mps must be finite and positive");
  }
  if (!std::isfinite(wheel_speed_relative_sigma) || wheel_speed_relative_sigma < 0.0) {
    fail("wheel_speed_relative_sigma must be finite and non-negative");
  }
  if (!positive_finite(wheel_lateral_sigma_mps)) {
    fail("wheel_lateral_sigma_mps must be finite and positive");
  }
  if (stale_timeout_ms <= 0 || stale_timeout_ms > 60000) {
    fail("stale_timeout_ms must be in (0, 60000]");
  }
  if (settle_ms < 0 || settle_ms > 10000) {
    fail("settle_ms must be in [0, 10000]");
  }
  if (max_line_bytes < 32 || max_line_bytes > 4096) {
    fail("max_line_bytes must be in [32, 4096]");
  }
  if (!positive_finite(gyro_bias_dwell_s) || gyro_bias_dwell_s > kMaxBiasSeconds) {
    fail("gyro_bias_dwell_s must be in (0, 600]");
  }
  if (!positive_finite(gyro_bias_window_s) || gyro_bias_window_s > kMaxBiasSeconds) {
    fail("gyro_bias_window_s must be in (0, 600]");
  }
  if (!positive_finite(gyro_bias_rotation_guard_rad_s) ||
    gyro_bias_rotation_guard_rad_s > kMaxRotationGuard)
  {
    fail("gyro_bias_rotation_guard_rad_s must be in (0, 1]");
  }
  if (!positive_finite(gyro_bias_blend) || gyro_bias_blend > 1.0) {
    fail("gyro_bias_blend must be in (0, 1]");
  }
  if (gyro_bias_standstill_max_delta_counts < 0 ||
    gyro_bias_standstill_max_delta_counts > kMaxStandstillDeltaCounts)
  {
    fail("gyro_bias_standstill_max_delta_counts must be in [0, 10]");
  }
  if (gyro_bias_standstill_max_net_counts < 0 ||
    gyro_bias_standstill_max_net_counts > kMaxStandstillNetCounts)
  {
    fail("gyro_bias_standstill_max_net_counts must be in [0, 100]");
  }
  if (!positive_finite(gyro_bias_max_wheel_gap_s) ||
    gyro_bias_max_wheel_gap_s > kMaxWheelGapSeconds)
  {
    fail("gyro_bias_max_wheel_gap_s must be in (0, 1]");
  }
}

SensorBridgeCore::SensorBridgeCore(SensorBridgeConfig config, ClockMapperConfig clock)
: config_(std::move(config)), mapper_(clock), resync_threshold_ns_(clock.silence_reset_ns)
{
  config_.validate();
  bias_dwell_us_ = std::llround(config_.gyro_bias_dwell_s * 1e6);
  bias_window_us_ = std::llround(config_.gyro_bias_window_s * 1e6);
  wheel_gap_us_ = std::llround(config_.gyro_bias_max_wheel_gap_s * 1e6);
  snapshot_.gyro_bias.enabled = config_.gyro_bias_enabled;
}

void SensorBridgeCore::on_link_up(int64_t host_now_ns)
{
  snapshot_.link_up = true;
  first_line_pending_ = true;
  settle_until_ns_ = host_now_ns + config_.settle_ms * kNsPerMs;
}

void SensorBridgeCore::on_link_down()
{
  snapshot_.link_up = false;
  snapshot_.mapper_ready = false;
  line_.clear();
  discarding_ = false;
  first_line_pending_ = false;
  settle_until_ns_ = -1;
  have_esp32_us_ = false;
  have_imu_seq_ = false;
  have_wheel_seq_ = false;
  decoder_.reset_baseline();
  mapper_.reset();
  reset_standstill();
  // A new link has to announce its firmware again (a reset on open prints the banner); what
  // was learned about the firmware, and a refusal, stay visible in the snapshot meanwhile.
  banner_seen_ = false;
}

bool SensorBridgeCore::stream_stale(const StreamStats & stream, int64_t now_ns) const
{
  return !snapshot_.link_up || stream.last_published_receipt_ns < 0 ||
         now_ns - stream.last_published_receipt_ns > config_.stale_timeout_ms * kNsPerMs;
}

BridgeOutput SensorBridgeCore::feed(std::string_view bytes, int64_t host_receipt_ns)
{
  BridgeOutput out;
  for (const char c : bytes) {
    if (c == '\n') {
      if (discarding_) {
        discarding_ = false;
      } else {
        handle_line(line_, host_receipt_ns, out);
      }
      line_.clear();
      continue;
    }
    if (discarding_) {
      continue;
    }
    line_.push_back(c);
    if (static_cast<int64_t>(line_.size()) > config_.max_line_bytes) {
      discarding_ = true;
      line_.clear();
      ++snapshot_.overlong_lines;
      decoder_.reset_baseline();
    }
  }
  return out;
}

void SensorBridgeCore::handle_line(std::string_view line, int64_t receipt_ns, BridgeOutput & out)
{
  // Opening the port can land mid-line; a damaged first line is not a link fault.
  if (receipt_ns < settle_until_ns_ && !is_banner_line(line)) {
    ++snapshot_.settle_discarded;
    first_line_pending_ = false;
    return;
  }
  const bool first_line = first_line_pending_;
  first_line_pending_ = false;
  const DecodeResult result = decoder_.decode(line, receipt_ns);
  if (const auto * banner = std::get_if<BannerEvent>(&result)) {
    ++snapshot_.banners;
    banner_seen_ = true;
    have_esp32_us_ = false;
    have_imu_seq_ = false;
    have_wheel_seq_ = false;
    decoder_.reset_baseline();
    mapper_.reset();
    snapshot_.mapper_ready = false;
    reset_standstill();
    const bool drive = config_.expected_firmware == ExpectedFirmware::LegacyPwm;
    switch (banner->kind) {
      case BannerEvent::Kind::Sensors:
        snapshot_.firmware = FirmwareKind::Sensors;
        snapshot_.refused = drive;
        if (drive) {
          out.errors.push_back(
            "ESP32 reports SENSORS firmware; vehicle_link needs the drive firmware "
            "(READY,UAMC,1,LEGACY_PWM) and publishes nothing");
        }
        break;
      case BannerEvent::Kind::LegacyPwm:
        snapshot_.firmware = FirmwareKind::LegacyPwm;
        snapshot_.refused = !drive;
        if (!drive) {
          out.errors.push_back(
            "ESP32 reports LEGACY_PWM firmware; the sensor bridge needs sensors-only firmware "
            "(READY,UAMC,1,SENSORS) and publishes nothing");
        }
        break;
      case BannerEvent::Kind::PwmAttachFault:
        snapshot_.firmware = FirmwareKind::PwmAttachFault;
        snapshot_.refused = true;
        out.errors.push_back("ESP32 reported a PWM attach fault; the sensor bridge publishes nothing");
        break;
    }
    return;
  }
  if (const auto * rejected = std::get_if<Rejected>(&result)) {
    if (first_line) {
      return;
    }
    if (rejected->reason == Rejected::Reason::BadCrc) {
      ++snapshot_.crc_rejects;
    } else {
      ++snapshot_.other_rejects;
    }
    return;
  }
  const bool data = std::holds_alternative<ImuSample>(result) ||
    std::holds_alternative<WheelSample>(result);
  if (data && config_.expected_firmware == ExpectedFirmware::LegacyPwm && !banner_seen_)
  {
    // No banner yet on this link: the frame may be stale bytes from an earlier session.
    ++snapshot_.settle_discarded;
    return;
  }
  if (const auto * imu = std::get_if<ImuSample>(&result)) {
    handle_imu(*imu, receipt_ns, out);
  } else if (const auto * wheel = std::get_if<WheelSample>(&result)) {
    handle_wheel(*wheel, receipt_ns, out);
  }
}

void SensorBridgeCore::count_sequence(
  StreamStats & stream, uint32_t sequence, bool & have_prev, uint32_t & prev)
{
  if (have_prev) {
    const uint32_t expected = prev + 1u;
    if (sequence != expected) {
      ++stream.sequence_gaps;
      const uint32_t missing = sequence - expected;
      if (missing < 0x80000000u) {
        stream.missing_frames += missing;
      }
    }
  }
  have_prev = true;
  prev = sequence;
}

void SensorBridgeCore::check_resync(int64_t esp32_us)
{
  if (have_esp32_us_ && (esp32_us - last_esp32_us_) * 1000 > resync_threshold_ns_) {
    // Frames before the leap came from another time (stale buffered bytes): restart.
    ++snapshot_.resyncs;
    have_imu_seq_ = false;
    have_wheel_seq_ = false;
    decoder_.reset_baseline();
    mapper_.reset();
    snapshot_.mapper_ready = false;
    reset_standstill();
  }
  have_esp32_us_ = true;
  last_esp32_us_ = esp32_us;
}

void SensorBridgeCore::handle_imu(const ImuSample & s, int64_t receipt_ns, BridgeOutput & out)
{
  if (snapshot_.refused) {
    ++snapshot_.refused_frames;
    return;
  }
  check_resync(s.esp32_us);
  mapper_.observe(s.esp32_us, receipt_ns);
  snapshot_.mapper_ready = mapper_.ready();
  ++snapshot_.imu.accepted;
  count_sequence(snapshot_.imu, s.sequence, have_imu_seq_, imu_seq_);
  const bool usable = s.valid && s.accel_m_s2 && s.gyro_rad_s;
  std::array<double, 3> gyro{};
  if (usable) {
    // Learning needs sample times only, not the host clock mapping, so it runs before the
    // mapper is ready.
    gyro = *s.gyro_rad_s;
    update_gyro_bias(s.esp32_us, gyro);
    // Scale last: bias is learned and subtracted in raw sensor units.
    for (size_t i = 0; i < 3; ++i) {
      gyro[i] *= config_.gyro_scale[i];
    }
  }
  const auto stamp = mapper_.map(s.esp32_us);
  if (!stamp || !usable) {
    return;
  }
  ImuOutput o;
  o.stamp_steady_ns = *stamp;
  o.accel_m_s2 = *s.accel_m_s2;
  o.gyro_rad_s = gyro;
  out.imu.push_back(o);
  ++snapshot_.imu.published;
  snapshot_.imu.last_published_receipt_ns = receipt_ns;
}

void SensorBridgeCore::handle_wheel(const WheelSample & s, int64_t receipt_ns, BridgeOutput & out)
{
  if (snapshot_.refused) {
    ++snapshot_.refused_frames;
    return;
  }
  check_resync(s.esp32_us);
  mapper_.observe(s.esp32_us, receipt_ns);
  snapshot_.mapper_ready = mapper_.ready();
  ++snapshot_.wheel.accepted;
  const bool contiguous = have_wheel_seq_ && s.sequence == wheel_seq_ + 1u;
  count_sequence(snapshot_.wheel, s.sequence, have_wheel_seq_, wheel_seq_);
  note_wheel_for_bias(s, contiguous);
  const auto stamp = mapper_.map(s.esp32_us);
  if (!stamp) {
    return;
  }

  WheelEncoderOutput e;
  e.stamp_steady_ns = *stamp;
  e.sequence = s.sequence;
  e.state = wheel_state(s.state);
  e.magnet_status_valid = s.magnet_status.has_value();
  e.magnet_status = s.magnet_status.value_or(0);
  e.raw_counts_valid = s.raw_counts.has_value();
  e.raw_counts = s.raw_counts.value_or(0);
  e.delta_valid = s.delta_counts.has_value();
  e.delta_counts = s.delta_counts.value_or(0);
  e.rate_valid = s.shaft_rad_s.has_value();
  e.shaft_rad_s = s.shaft_rad_s.value_or(0.0);
  out.encoder.push_back(e);
  ++snapshot_.wheel.published;
  snapshot_.wheel.last_published_receipt_ns = receipt_ns;

  if (s.shaft_rad_s) {
    const double counts_per_s = *s.shaft_rad_s / kTau * kCountsPerTurn;
    WheelTwistOutput t;
    // The stamp is the later sample of the pair that produced the rate.
    t.stamp_steady_ns = *stamp;
    t.linear_x_mps = config_.wheel_forward_sign * counts_per_s * config_.wheel_m_per_count;
    const double sigma =
      config_.wheel_speed_sigma_mps + config_.wheel_speed_relative_sigma * std::fabs(t.linear_x_mps);
    t.variance_x = sigma * sigma;
    t.variance_y = config_.wheel_lateral_sigma_mps * config_.wheel_lateral_sigma_mps;
    out.twist.push_back(t);
  }
}

void SensorBridgeCore::discard_bias_window()
{
  window_samples_ = 0;
  window_sum_ = {};
  window_net_counts_ = 0;
}

void SensorBridgeCore::reset_standstill()
{
  discard_bias_window();
  still_run_ = false;
  guard_episode_ = false;
  snapshot_.gyro_bias.standstill = false;
}

void SensorBridgeCore::restart_dwell(int64_t esp32_us)
{
  discard_bias_window();
  still_since_us_ = esp32_us;
  snapshot_.gyro_bias.standstill = false;
}

void SensorBridgeCore::note_wheel_for_bias(const WheelSample & s, bool contiguous)
{
  if (!config_.gyro_bias_enabled) {
    return;
  }
  const bool quiet = s.state == 'V' && s.delta_counts &&
    std::llabs(static_cast<int64_t>(*s.delta_counts)) <=
    config_.gyro_bias_standstill_max_delta_counts;
  if (!quiet) {
    reset_standstill();
    return;
  }
  if (!still_run_ || !contiguous) {
    // First quiet frame of a run, or frames went missing in between: start the dwell again.
    discard_bias_window();
    still_run_ = true;
    still_since_us_ = s.esp32_us;
  } else if (window_samples_ > 0) {
    // Jitter that returns to its value nets out; a slow roll adds up and ends the window.
    window_net_counts_ += *s.delta_counts;
    if (std::llabs(window_net_counts_) > config_.gyro_bias_standstill_max_net_counts) {
      restart_dwell(s.esp32_us);
    }
  }
  last_wheel_us_ = s.esp32_us;
}

void SensorBridgeCore::update_gyro_bias(int64_t esp32_us, std::array<double, 3> & gyro)
{
  if (!config_.gyro_bias_enabled) {
    return;
  }
  GyroBiasStatus & status = snapshot_.gyro_bias;
  if (still_run_ && esp32_us - last_wheel_us_ > wheel_gap_us_) {
    // The wheel stream went quiet: standstill is no longer evidenced, whatever frames follow.
    reset_standstill();
  }
  bool in_guard = true;
  for (const double g : gyro) {
    in_guard = in_guard && std::fabs(g) < config_.gyro_bias_rotation_guard_rad_s;
  }
  if (still_run_ && !in_guard) {
    // Real rotation, even with the encoder at zero. Its slow tail may fall below the guard
    // again, so the dwell starts over. A continuous rotation counts once.
    if (!guard_episode_) {
      ++status.guard_rejections;
    }
    guard_episode_ = true;
    restart_dwell(esp32_us);
  } else if (in_guard || !still_run_) {
    guard_episode_ = false;
  }
  const bool wheel_still = still_run_ && esp32_us - still_since_us_ >= bias_dwell_us_;
  status.standstill = wheel_still && in_guard;
  if (!status.standstill) {
    discard_bias_window();
  } else {
    if (window_samples_ == 0) {
      window_start_us_ = esp32_us;
    }
    for (size_t i = 0; i < 3; ++i) {
      window_sum_[i] += gyro[i];
    }
    ++window_samples_;
    if (esp32_us - window_start_us_ >= bias_window_us_) {
      for (size_t i = 0; i < 3; ++i) {
        const double mean = window_sum_[i] / static_cast<double>(window_samples_);
        status.bias_rad_s[i] = status.learned ?
          status.bias_rad_s[i] + config_.gyro_bias_blend * (mean - status.bias_rad_s[i]) :
          mean;
      }
      status.learned = true;
      ++status.windows_learned;
      discard_bias_window();
    }
  }
  if (status.learned) {
    for (size_t i = 0; i < 3; ++i) {
      gyro[i] -= status.bias_rad_s[i];
    }
  }
}

}  // namespace uamc::sensor_bridge
