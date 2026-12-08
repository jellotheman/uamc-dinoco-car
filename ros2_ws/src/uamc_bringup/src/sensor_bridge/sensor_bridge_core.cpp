#include "sensor_bridge_core.hpp"

#include <cmath>
#include <stdexcept>

namespace uamc::sensor_bridge
{
namespace
{

constexpr double kTau = 6.283185307179586476925286766559;
constexpr int64_t kNsPerMs = 1'000'000;
/// The AS5600 resolves 12 bits; the decoder's shaft rate assumes the same.
constexpr double kCountsPerTurn = 4096.0;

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
  if (stale_timeout_ms <= 0 || stale_timeout_ms > 60000) {
    fail("stale_timeout_ms must be in (0, 60000]");
  }
  if (settle_ms < 0 || settle_ms > 10000) {
    fail("settle_ms must be in [0, 10000]");
  }
  if (max_line_bytes < 32 || max_line_bytes > 4096) {
    fail("max_line_bytes must be in [32, 4096]");
  }
}

SensorBridgeCore::SensorBridgeCore(SensorBridgeConfig config, ClockMapperConfig clock)
: config_(std::move(config)), mapper_(clock), resync_threshold_ns_(clock.silence_reset_ns)
{
  config_.validate();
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
    have_esp32_us_ = false;
    have_imu_seq_ = false;
    have_wheel_seq_ = false;
    decoder_.reset_baseline();
    mapper_.reset();
    snapshot_.mapper_ready = false;
    switch (banner->kind) {
      case BannerEvent::Kind::Sensors:
        snapshot_.firmware = FirmwareKind::Sensors;
        snapshot_.refused = false;
        break;
      case BannerEvent::Kind::LegacyPwm:
        snapshot_.firmware = FirmwareKind::LegacyPwm;
        snapshot_.refused = true;
        out.errors.push_back(
          "ESP32 reports LEGACY_PWM firmware; the sensor bridge needs sensors-only firmware "
          "(READY,UAMC,1,SENSORS) and publishes nothing");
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
  const auto stamp = mapper_.map(s.esp32_us);
  if (!stamp || !s.valid || !s.accel_m_s2 || !s.gyro_rad_s) {
    return;
  }
  ImuOutput o;
  o.stamp_steady_ns = *stamp;
  o.accel_m_s2 = *s.accel_m_s2;
  o.gyro_rad_s = *s.gyro_rad_s;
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
  count_sequence(snapshot_.wheel, s.sequence, have_wheel_seq_, wheel_seq_);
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
    out.twist.push_back(t);
  }
}

}  // namespace uamc::sensor_bridge
