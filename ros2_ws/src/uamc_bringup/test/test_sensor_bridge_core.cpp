#include <gtest/gtest.h>

#include <array>
#include <cmath>
#include <cstdio>
#include <functional>
#include <limits>
#include <stdexcept>
#include <string>
#include <vector>

#include "esp32_protocol.hpp"
#include "sensor_bridge_core.hpp"

using namespace uamc::sensor_bridge;

namespace
{

std::string frame(const std::string & payload)
{
  char crc[8];
  std::snprintf(crc, sizeof(crc), ",%04X\n", uamc::physical_adapter::crc16_ccitt_false(payload));
  return payload + crc;
}

constexpr double kTau = 6.283185307179586;
constexpr int64_t kMs = 1'000'000;

// The core has no calibration defaults: the physical profile is the only source, so tests
// state every value they depend on.
SensorBridgeConfig config()
{
  SensorBridgeConfig c;
  c.serial_device = "/dev/null";
  c.serial_baud = 115200;
  c.stale_timeout_ms = 500;
  c.max_line_bytes = 128;
  c.settle_ms = 200;
  c.wheel_forward_sign = -1;
  c.wheel_m_per_count = 1.4551e-5;
  c.gyro_noise_sigma_rad_s = {0.0013, 0.0015, 0.0011};
  c.gyro_scale = {1.0, 1.0, 1.0};
  c.accel_noise_sigma_m_s2 = {0.014, 0.020, 0.023};
  c.wheel_speed_sigma_mps = 0.01;
  c.wheel_speed_relative_sigma = 0.03;
  c.wheel_lateral_sigma_mps = 0.05;
  c.gyro_bias_enabled = true;
  c.gyro_bias_dwell_s = 1.0;
  c.gyro_bias_window_s = 2.0;
  c.gyro_bias_rotation_guard_rad_s = 0.02;
  c.gyro_bias_blend = 0.2;
  c.gyro_bias_standstill_max_delta_counts = 1;
  c.gyro_bias_standstill_max_net_counts = 2;
  c.gyro_bias_max_wheel_gap_s = 0.05;
  return c;
}

// Mapper that is ready after one frame, so tests can follow single-frame behaviour.
ClockMapperConfig instant()
{
  ClockMapperConfig m;
  m.min_observations = 1;
  return m;
}

TEST(SensorBridgeConfig, ExplicitCalibrationValidates)
{
  EXPECT_NO_THROW(config().validate());
}

TEST(SensorBridgeConfig, UncalibratedConfigIsRejected)
{
  SensorBridgeConfig c;
  c.serial_device = "/dev/null";
  EXPECT_THROW(c.validate(), std::invalid_argument);
}

TEST(SensorBridgeConfig, RejectsBadValues)
{
  auto bad = [](auto mutate) {
      auto c = config();
      mutate(c);
      EXPECT_THROW(c.validate(), std::invalid_argument);
    };
  bad([](auto & c) {c.serial_device.clear();});
  bad([](auto & c) {c.serial_baud = 0;});
  bad([](auto & c) {c.imu_frame_id.clear();});
  bad([](auto & c) {c.base_frame_id.clear();});
  bad([](auto & c) {c.wheel_forward_sign = 0;});
  bad([](auto & c) {c.wheel_forward_sign = 2;});
  bad([](auto & c) {c.wheel_m_per_count = 0.0;});
  bad([](auto & c) {c.wheel_m_per_count = std::nan("");});
  bad([](auto & c) {c.gyro_noise_sigma_rad_s[1] = 0.0;});
  bad([](auto & c) {c.accel_noise_sigma_m_s2[2] = -1.0;});
  bad([](auto & c) {c.gyro_scale = {};});  // unset
  bad([](auto & c) {c.gyro_scale[0] = 0.79;});
  bad([](auto & c) {c.gyro_scale[1] = 1.26;});
  bad([](auto & c) {c.gyro_scale[2] = std::nan("");});
  bad([](auto & c) {c.gyro_scale[2] = std::numeric_limits<double>::infinity();});
  bad([](auto & c) {c.wheel_speed_sigma_mps = -0.1;});
  bad([](auto & c) {c.wheel_speed_relative_sigma = std::nan("");});
  bad([](auto & c) {c.stale_timeout_ms = 0;});
  bad([](auto & c) {c.max_line_bytes = 16;});
  bad([](auto & c) {c.settle_ms = -1;});
  bad([](auto & c) {c.settle_ms = 10001;});
  bad([](auto & c) {c.gyro_bias_dwell_s = 0.0;});
  bad([](auto & c) {c.gyro_bias_dwell_s = -1.0;});
  bad([](auto & c) {c.gyro_bias_dwell_s = std::nan("");});
  bad([](auto & c) {c.gyro_bias_window_s = 0.0;});
  bad([](auto & c) {c.gyro_bias_window_s = std::numeric_limits<double>::infinity();});
  bad([](auto & c) {c.gyro_bias_rotation_guard_rad_s = 0.0;});
  bad([](auto & c) {c.gyro_bias_rotation_guard_rad_s = 5.0;});
  bad([](auto & c) {c.gyro_bias_blend = 0.0;});
  bad([](auto & c) {c.gyro_bias_blend = 1.01;});
  bad([](auto & c) {c.gyro_bias_blend = std::nan("");});
  bad([](auto & c) {c.wheel_lateral_sigma_mps = 0.0;});
  bad([](auto & c) {c.wheel_lateral_sigma_mps = std::nan("");});
  bad([](auto & c) {c.gyro_bias_standstill_max_delta_counts = -1;});
  bad([](auto & c) {c.gyro_bias_standstill_max_delta_counts = 11;});
  bad([](auto & c) {c.gyro_bias_standstill_max_net_counts = -1;});
  bad([](auto & c) {c.gyro_bias_standstill_max_net_counts = 101;});
  bad([](auto & c) {c.gyro_bias_max_wheel_gap_s = 0.0;});
  bad([](auto & c) {c.gyro_bias_max_wheel_gap_s = 1.5;});
  bad([](auto & c) {c.gyro_bias_max_wheel_gap_s = std::nan("");});
  // Disabled learning still needs complete settings: the profile always supplies them.
  bad([](auto & c) {c.gyro_bias_enabled = false; c.gyro_bias_blend = 0.0;});
}

TEST(SensorBridgeCore, ImuSampleIsScaledAndStampedAtSampleTime)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed(frame("I1,1,1000000,1,981,-50,200,900,-1800,45"), 5'000 * kMs);
  ASSERT_EQ(out.imu.size(), 1u);
  EXPECT_NEAR(out.imu[0].accel_m_s2[0], 9.81, 1e-12);
  EXPECT_NEAR(out.imu[0].gyro_rad_s[1], -2.0, 1e-12);
  // First frame sets the offset, so the sample maps exactly to its receipt time.
  EXPECT_EQ(out.imu[0].stamp_steady_ns, 5'000 * kMs);
  // A later frame with extra latency still maps by ESP32 time.
  out = core.feed(frame("I1,2,1020000,1,0,0,981,0,0,0"), 5'020 * kMs + 7 * kMs);
  ASSERT_EQ(out.imu.size(), 1u);
  EXPECT_EQ(out.imu[0].stamp_steady_ns, 5'020 * kMs);
}

TEST(SensorBridgeCore, InvalidImuSampleIsNeverPublishedAsZeros)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed(frame("I1,1,1000,0,0,0,0,0,0,0"), 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().imu.accepted, 1u);
  EXPECT_EQ(core.snapshot().imu.published, 0u);
}

TEST(SensorBridgeCore, WheelSpeedUsesForwardSignAndUnits)
{
  SensorBridgeCore core(config(), instant());  // sign -1, 1.4551e-5 m/count
  core.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  auto out = core.feed(frame("W1,11,110000,V,32,990,-10"), 1'010 * kMs);
  // -10 counts in 10 ms is -1000 counts/s; the sign flips it to forward.
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_NEAR(out.twist[0].linear_x_mps, 1000.0 * 1.4551e-5, 1e-9);
  EXPECT_EQ(out.twist[0].stamp_steady_ns, 1'010 * kMs);
  // sigma = 0.01 + 0.03 * 0.014551
  const double sigma = 0.01 + 0.03 * 0.014551;
  EXPECT_NEAR(out.twist[0].variance_x, sigma * sigma, 1e-9);
  // The vy = 0 measurement carries the profile's lateral sigma, whatever the speed.
  EXPECT_NEAR(out.twist[0].variance_y, 0.05 * 0.05, 1e-12);

  auto c = config();
  c.wheel_forward_sign = 1;
  SensorBridgeCore plus(c, instant());
  plus.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  out = plus.feed(frame("W1,11,110000,V,32,990,-10"), 1'010 * kMs);
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_NEAR(out.twist[0].linear_x_mps, -1000.0 * 1.4551e-5, 1e-9);
}

TEST(SensorBridgeCore, EncoderTopicCarriesEveryWheelFrameAndGapCount)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, WheelState::Baseline);
  EXPECT_TRUE(out.encoder[0].raw_counts_valid);
  EXPECT_EQ(out.encoder[0].raw_counts, 1000);
  EXPECT_FALSE(out.encoder[0].delta_valid);
  EXPECT_FALSE(out.encoder[0].rate_valid);
  EXPECT_TRUE(out.twist.empty());

  out = core.feed(frame("W1,11,110000,V,32,1010,10"), 1'010 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_TRUE(out.encoder[0].delta_valid);
  EXPECT_EQ(out.encoder[0].delta_counts, 10);
  EXPECT_TRUE(out.encoder[0].rate_valid);
  EXPECT_NEAR(out.encoder[0].shaft_rad_s, 10.0 / 4096.0 * kTau / 0.01, 1e-9);
  EXPECT_EQ(core.snapshot().wheel.sequence_gaps, 0u);

  // Two frames lost.
  out = core.feed(frame("W1,14,140000,V,32,1040,30"), 1'040 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(core.snapshot().wheel.sequence_gaps, 1u);
  EXPECT_FALSE(out.encoder[0].rate_valid);  // decoder rule: not consecutive
  EXPECT_TRUE(out.twist.empty());
  EXPECT_EQ(core.snapshot().wheel.missing_frames, 2u);
}

TEST(SensorBridgeCore, ErrorAndMagnetFramesAreRecordedWithAbsentValues)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed(frame("W1,1,1000,E,-1,-1,0"), 1 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, WheelState::Error);
  EXPECT_FALSE(out.encoder[0].magnet_status_valid);
  EXPECT_EQ(out.encoder[0].magnet_status, 0);
  EXPECT_FALSE(out.encoder[0].raw_counts_valid);
  EXPECT_EQ(out.encoder[0].raw_counts, 0);
  EXPECT_FALSE(out.encoder[0].delta_valid);
  EXPECT_TRUE(out.twist.empty());
  out = core.feed(frame("W1,2,2000,M,0,0,0"), 2 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, WheelState::MissingMagnet);
  EXPECT_TRUE(out.encoder[0].magnet_status_valid);
  EXPECT_EQ(out.encoder[0].magnet_status, 0);
  EXPECT_TRUE(out.encoder[0].raw_counts_valid);
  EXPECT_EQ(out.encoder[0].raw_counts, 0);
}

TEST(SensorBridgeCore, CrcErrorIsCountedAndNothingPublished)
{
  SensorBridgeCore core(config(), instant());
  std::string bad = frame("I1,1,1000,1,981,0,0,0,0,0");
  bad[bad.size() - 3] = bad[bad.size() - 3] == '0' ? '1' : '0';
  auto out = core.feed(bad, 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().crc_rejects, 1u);
}

TEST(SensorBridgeCore, LinesAssembleAcrossChunksAndShareNoState)
{
  SensorBridgeCore core(config(), instant());
  const std::string text = frame("I1,1,1000,1,981,0,0,0,0,0");
  auto out = core.feed(text.substr(0, 9), 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  out = core.feed(text.substr(9), 2 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCore, OverlongLineIsDiscardedAndWheelBaselineDropped)
{
  auto c = config();
  c.max_line_bytes = 64;
  SensorBridgeCore core(c, instant());
  core.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  core.feed(std::string(200, 'x'), 1'005 * kMs);  // no newline, over the limit
  // The tail of the garbage line ends here; it must not be decoded.
  core.feed("tail\n", 1'006 * kMs);
  EXPECT_EQ(core.snapshot().overlong_lines, 1u);
  auto out = core.feed(frame("W1,11,110000,V,32,1010,10"), 1'010 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_FALSE(out.encoder[0].rate_valid);  // baseline was reset
  EXPECT_TRUE(out.twist.empty());
}

TEST(SensorBridgeCore, SensorsBannerRebaselinesClockAndWheel)
{
  SensorBridgeCore core(config(), instant());
  core.feed(frame("W1,10,5000000,B,32,1000,0"), 1'000 * kMs);  // offset -4000 ms
  auto out = core.feed("READY,UAMC,1,SENSORS\n", 1'300 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::Sensors);
  EXPECT_EQ(core.snapshot().banners, 1u);
  // The ESP32 clock keeps increasing, so only the banner can trigger the reset: without
  // it the old -4000 ms offset would stay the window minimum and the stamp would be
  // 1100 ms instead of the receipt time. The sequence restarts too.
  out = core.feed(frame("W1,0,5100000,B,32,1000,0"), 1'400 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].stamp_steady_ns, 1'400 * kMs);
  EXPECT_EQ(core.snapshot().wheel.sequence_gaps, 0u);
  out = core.feed(frame("W1,1,5110000,V,32,1010,10"), 1'410 * kMs);
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_EQ(out.twist[0].stamp_steady_ns, 1'410 * kMs);
}

TEST(SensorBridgeCore, LegacyPwmBannerRefusesAllFurtherOutput)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed("READY,UAMC,1,LEGACY_PWM\n", 1 * kMs);
  EXPECT_FALSE(out.errors.empty());
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::LegacyPwm);
  out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 2 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().refused_frames, 1u);
  // Reflashed sensors firmware lifts the refusal.
  core.feed("READY,UAMC,1,SENSORS\n", 3 * kMs);
  EXPECT_FALSE(core.snapshot().refused);
  out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 4 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCore, PwmAttachFaultAlsoRefuses)
{
  SensorBridgeCore core(config(), instant());
  auto out = core.feed("FAULT,UAMC,1,PWM_ATTACH\n", 1 * kMs);
  EXPECT_FALSE(out.errors.empty());
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::PwmAttachFault);
}

TEST(SensorBridgeCore, ClockIsNotReadyUntilEnoughFramesHaveBeenSeen)
{
  SensorBridgeCore core(config());  // default mapper: needs ClockMapperConfig::min_observations
  const int needed = ClockMapperConfig{}.min_observations;
  ASSERT_GT(needed, 1);
  for (int i = 0; i < needed - 1; ++i) {
    const auto out = core.feed(
      frame("I1," + std::to_string(i) + "," + std::to_string(1000 * i) + ",1,981,0,0,0,0,0"),
      (5 + i) * kMs);
    EXPECT_TRUE(out.imu.empty()) << i;
  }
  EXPECT_FALSE(core.snapshot().mapper_ready);
  const auto out = core.feed(
    frame("I1,9," + std::to_string(1000 * (needed - 1)) + ",1,981,0,0,0,0,0"),
    (5 + needed - 1) * kMs);
  EXPECT_TRUE(core.snapshot().mapper_ready);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCore, StreamOfInvalidImuFramesIsStale)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  // The BNO055 left sensor mode: frames keep coming at 50 Hz with valid=0.
  for (int i = 0; i < 100; ++i) {
    core.feed(frame("I1," + std::to_string(i) + "," + std::to_string(20000 * i) + ",0,0,0,0,0,0,0"),
      1'000 * kMs + i * 20 * kMs);
  }
  EXPECT_EQ(core.snapshot().imu.accepted, 100u);
  EXPECT_EQ(core.snapshot().imu.published, 0u);
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 3'000 * kMs));
  // One valid frame makes the stream fresh until the timeout passes.
  core.feed(frame("I1,100,2000000,1,981,0,0,0,0,0"), 3'000 * kMs);
  EXPECT_FALSE(core.stream_stale(core.snapshot().imu, 3'100 * kMs));
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 3'501 * kMs));
}

TEST(SensorBridgeCore, WheelFramesBeforeTheClockIsReadyAreNotFresh)
{
  SensorBridgeCore core(config());
  core.on_link_up(0);
  core.feed(frame("W1,1,1000,B,32,1000,0"), 1'000 * kMs);
  EXPECT_EQ(core.snapshot().wheel.accepted, 1u);
  EXPECT_EQ(core.snapshot().wheel.published, 0u);
  EXPECT_TRUE(core.stream_stale(core.snapshot().wheel, 1'001 * kMs));
}

TEST(SensorBridgeCore, StaleWhenSilentOrLinkDown)
{
  SensorBridgeCore core(config(), instant());
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 0));  // never received
  core.on_link_up(0);
  core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 1'000 * kMs);
  EXPECT_FALSE(core.stream_stale(core.snapshot().imu, 1'400 * kMs));
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 1'501 * kMs));
  core.on_link_down();
  EXPECT_FALSE(core.snapshot().link_up);
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 1'001 * kMs));
}

}  // namespace

TEST(SensorBridgeCore, FirstFrameOnALinkSetsTheBaselineAndCountsNoGap)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  // The ESP32 has been running for a while: opening the port does not reset it.
  core.feed(frame("I1,271740,5000000,1,981,0,0,0,0,0"), 1'000 * kMs);
  core.feed(frame("W1,543480,5000000,B,32,1000,0"), 1'000 * kMs);
  EXPECT_EQ(core.snapshot().imu.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().imu.missing_frames, 0u);
  EXPECT_EQ(core.snapshot().wheel.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().wheel.missing_frames, 0u);
  core.feed(frame("I1,271741,5020000,1,981,0,0,0,0,0"), 1'020 * kMs);
  EXPECT_EQ(core.snapshot().imu.sequence_gaps, 0u);
}

TEST(SensorBridgeCore, FirstFrameAfterReconnectSetsANewBaseline)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  core.feed(frame("I1,10,1000000,1,981,0,0,0,0,0"), 1'000 * kMs);
  core.on_link_down();
  core.on_link_up(0);
  core.feed(frame("I1,900000,9000000,1,981,0,0,0,0,0"), 9'000 * kMs);
  EXPECT_EQ(core.snapshot().imu.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().imu.missing_frames, 0u);
}

TEST(SensorBridgeCore, DamagedFirstLineAfterOpenIsNotCountedAsACrcReject)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  // The port opened mid-line, so the first line can be damaged yet still look like a frame.
  std::string damaged = frame("I1,5,1000000,1,981,0,0,0,0,0");
  damaged[damaged.size() - 3] = damaged[damaged.size() - 3] == '0' ? '1' : '0';
  auto out = core.feed(damaged + frame("I1,6,1020000,1,981,0,0,0,0,0"), 1'000 * kMs);
  EXPECT_EQ(core.snapshot().crc_rejects, 0u);
  EXPECT_EQ(core.snapshot().other_rejects, 0u);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCore, WholeFirstLineAfterOpenIsStillDecoded)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  auto out = core.feed(frame("I1,5,1000000,1,981,0,0,0,0,0"), 1'000 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCore, CrcRejectAfterTheFirstLineStillCounts)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  core.feed(frame("I1,5,1000000,1,981,0,0,0,0,0"), 1'000 * kMs);
  std::string bad = frame("I1,6,1020000,1,981,0,0,0,0,0");
  bad[bad.size() - 3] = bad[bad.size() - 3] == '0' ? '1' : '0';
  core.feed(bad, 1'020 * kMs);
  EXPECT_EQ(core.snapshot().crc_rejects, 1u);
}

TEST(SensorBridgeCore, StaleBurstDuringSettleWindowIsDroppedWithoutCounting)
{
  // Ten frames would be enough to make the clock ready: they must not publish.
  SensorBridgeCore core(config(), ClockMapperConfig{});
  core.on_link_up(1'000 * kMs);
  size_t published = 0;
  for (int i = 0; i < 12; ++i) {
    const std::string imu = "I1," + std::to_string(i) + "," + std::to_string(100000 + i * 20000) +
      ",1,981,0,0,0,0,0";
    const std::string wheel = "W1," + std::to_string(i) + "," + std::to_string(100000 + i * 10000) +
      ",B,32,1000,0";
    auto out = core.feed(frame(imu) + frame(wheel), (1'000 + 10 + i) * kMs);
    published += out.imu.size() + out.encoder.size() + out.twist.size();
  }
  EXPECT_EQ(published, 0u);
  EXPECT_EQ(core.snapshot().settle_discarded, 24u);
  EXPECT_FALSE(core.snapshot().mapper_ready);
  EXPECT_EQ(core.snapshot().imu.accepted, 0u);
  EXPECT_EQ(core.snapshot().crc_rejects, 0u);

  // Live frames after the window: baselines start here, so nothing is missing.
  core.feed(frame("I1,271740,5000000,1,981,0,0,0,0,0"), 1'300 * kMs);
  core.feed(frame("W1,543480,5000000,B,32,1000,0"), 1'300 * kMs);
  core.feed(frame("I1,271741,5020000,1,981,0,0,0,0,0"), 1'320 * kMs);
  EXPECT_EQ(core.snapshot().imu.accepted, 2u);
  EXPECT_EQ(core.snapshot().imu.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().imu.missing_frames, 0u);
  EXPECT_EQ(core.snapshot().wheel.missing_frames, 0u);
  EXPECT_EQ(core.snapshot().settle_discarded, 24u);
}

TEST(SensorBridgeCore, BannerDuringSettleWindowIsStillHonoured)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(1'000 * kMs);
  core.feed("READY,UAMC,1,SENSORS\n", 1'050 * kMs);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::Sensors);
  EXPECT_EQ(core.snapshot().settle_discarded, 0u);
}

TEST(SensorBridgeCore, ForwardClockJumpResyncsWithoutCountingMissingFrames)
{
  SensorBridgeCore core(config(), instant());
  core.feed(frame("I1,0,5000000,1,981,0,0,0,0,0"), 1'000 * kMs);
  core.feed(frame("W1,0,5000000,B,32,1000,0"), 1'000 * kMs);
  auto out = core.feed(frame("I1,1,5020000,1,981,0,0,0,0,0"), 1'020 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
  EXPECT_EQ(core.snapshot().resyncs, 0u);

  // The ESP32 clock leaps 90 minutes ahead: earlier frames were stale.
  const std::string live = "I1,271740,5400000000,1,981,0,0,0,0,0";
  out = core.feed(frame(live), 1'040 * kMs);
  EXPECT_EQ(core.snapshot().resyncs, 1u);
  EXPECT_EQ(core.snapshot().imu.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().imu.missing_frames, 0u);
  core.feed(frame("W1,543480,5400000000,B,32,1000,0"), 1'040 * kMs);
  EXPECT_EQ(core.snapshot().wheel.sequence_gaps, 0u);
  EXPECT_EQ(core.snapshot().wheel.missing_frames, 0u);
  EXPECT_EQ(core.snapshot().resyncs, 1u);

  // The clock re-learns: the next sample is stamped from the new offset.
  out = core.feed(frame("I1,271741,5400020000,1,981,0,0,0,0,0"), 1'060 * kMs);
  ASSERT_EQ(out.imu.size(), 1u);
  EXPECT_EQ(out.imu[0].stamp_steady_ns, 1'060 * kMs);
  EXPECT_EQ(core.snapshot().imu.missing_frames, 0u);
}

TEST(SensorBridgeCore, ResyncDropsTheWheelBaseline)
{
  SensorBridgeCore core(config(), instant());
  core.feed(frame("W1,10,5000000,B,32,1000,0"), 1'000 * kMs);
  core.feed(frame("W1,11,5010000,V,32,1010,10"), 1'010 * kMs);
  auto out = core.feed(frame("W1,900,9000000000,V,32,1020,10"), 1'020 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_FALSE(out.encoder[0].rate_valid);
  EXPECT_TRUE(out.twist.empty());
  EXPECT_EQ(core.snapshot().resyncs, 1u);
}

TEST(SensorBridgeCore, NormalStreamNeverResyncs)
{
  SensorBridgeCore core(config(), instant());
  core.on_link_up(0);
  for (int i = 0; i < 100; ++i) {
    core.feed(
      frame("I1," + std::to_string(i) + "," + std::to_string(5000000 + i * 20000) +
      ",1,981,0,0,0,0,0"),
      (1'000 + 20 * i) * kMs);
  }
  EXPECT_EQ(core.snapshot().resyncs, 0u);
  EXPECT_EQ(core.snapshot().settle_discarded, 0u);
  EXPECT_EQ(core.snapshot().imu.published, 100u);
}

// ---- Standstill gyro bias learning ------------------------------------------------------
//
// The rig plays a car: a wheel frame every 10 ms and an IMU frame every 20 ms, both stamped
// with the ESP32 clock the learner works on. IMU values are in raw LSB (1/900 rad/s).

namespace
{

/// Gyro values in raw LSB; whole numbers except for expected blended biases.
using Lsb = std::array<double, 3>;

double rad(double lsb) {return lsb / 900.0;}

class Rig
{
public:
  explicit Rig(SensorBridgeCore & core) : core_(core) {}

  /// Plays `ms` of time (multiples of 10) and returns the IMU samples published meanwhile.
  /// `wheel_delta` is the count delta of every wheel frame.
  std::vector<ImuOutput> run(int ms, Lsb gyro, int wheel_delta = 0)
  {
    return run_with(ms, gyro, [wheel_delta](int) {return wheel_delta;});
  }

  /// Like run(), with the count delta of each wheel frame chosen by `delta(frame_number)`,
  /// numbered from the start of the rig.
  std::vector<ImuOutput> run_with(int ms, Lsb gyro, const std::function<int(int)> & delta)
  {
    std::vector<ImuOutput> samples;
    for (int i = 0; i < ms / 10; ++i) {
      us_ += 10'000;
      wheel(delta(frame_++));
      if (tick_++ % 2 == 0) {
        append(samples, imu(gyro));
      }
    }
    return samples;
  }

  /// IMU frames only (the wheel link is silent).
  std::vector<ImuOutput> run_imu_only(int ms, Lsb gyro)
  {
    std::vector<ImuOutput> samples;
    for (int i = 0; i < ms / 20; ++i) {
      us_ += 20'000;
      append(samples, imu(gyro));
    }
    return samples;
  }

  void wheel(int delta, char state = 'V')
  {
    if (state == 'V' && !baselined_) {
      feed(frame("W1," + std::to_string(wheel_seq_++) + "," + std::to_string(us_) + ",B,32," +
        std::to_string(angle_) + ",0"));
      baselined_ = true;
      return;
    }
    if (state == 'V') {
      angle_ = ((angle_ + delta) % 4096 + 4096) % 4096;
    } else {
      baselined_ = false;
    }
    const std::string status = state == 'E' ? "-1" : state == 'M' ? "0" : "32";
    const std::string raw = state == 'E' ? "-1" : std::to_string(angle_);
    feed(frame("W1," + std::to_string(wheel_seq_++) + "," + std::to_string(us_) + "," + state +
      "," + status + "," + raw + "," + std::to_string(state == 'V' ? delta : 0)));
  }

  /// Loses `count` wheel frames from the sequence.
  void drop_wheel_frames(int count) {wheel_seq_ += count;}

  /// The ESP32 clock leaps by `us` (negative: backwards) with no banner.
  void jump_clock(int64_t us) {us_ += us;}

  /// The firmware restarts its sequence numbers without any banner reaching the host.
  void restart_sequences()
  {
    wheel_seq_ = 0;
    imu_seq_ = 0;
  }

  /// Boot banner: the firmware restarts its sequence numbers and wheel baseline.
  void banner()
  {
    core_.feed("READY,UAMC,1,SENSORS\n", receipt());
    wheel_seq_ = 0;
    imu_seq_ = 0;
    baselined_ = false;
  }

private:
  int64_t receipt() const {return us_ * 1000 + 1'000'000'000;}

  void feed(const std::string & text) {core_.feed(text, receipt());}

  BridgeOutput imu(Lsb g)
  {
    return core_.feed(
      frame("I1," + std::to_string(imu_seq_++) + "," + std::to_string(us_) + ",1,0,0,981," +
      std::to_string(static_cast<int>(g[0])) + "," + std::to_string(static_cast<int>(g[1])) + "," +
      std::to_string(static_cast<int>(g[2]))),
      receipt());
  }

  static void append(std::vector<ImuOutput> & into, const BridgeOutput & out)
  {
    into.insert(into.end(), out.imu.begin(), out.imu.end());
  }

  SensorBridgeCore & core_;
  int64_t us_{100'000'000};
  int tick_{0};
  int frame_{0};
  int wheel_seq_{0};
  int imu_seq_{0};
  int angle_{1000};
  bool baselined_{false};
};

SensorBridgeCore make_core(SensorBridgeConfig c = config())
{
  return SensorBridgeCore(c, instant());
}

void expect_gyro(const ImuOutput & sample, double x, double y, double z)
{
  EXPECT_NEAR(sample.gyro_rad_s[0], x, 1e-12);
  EXPECT_NEAR(sample.gyro_rad_s[1], y, 1e-12);
  EXPECT_NEAR(sample.gyro_rad_s[2], z, 1e-12);
}

void expect_bias(const SensorBridgeCore & core, Lsb lsb, double tolerance = 1e-12)
{
  const auto bias = core.snapshot().gyro_bias.bias_rad_s;
  for (size_t i = 0; i < 3; ++i) {
    EXPECT_NEAR(bias[i], rad(lsb[i]), tolerance) << "axis " << i;
  }
}

TEST(GyroBias, ConstantBiasIsLearnedAfterDwellAndWindowAndRemoved)
{
  auto core = make_core();
  Rig rig(core);
  const Lsb bias{1, -2, 1};  // about the measured 0.001 rad/s per axis

  // Dwell (1 s) plus window (2 s): nothing yet, and samples pass through uncorrected.
  auto before = rig.run(2'800, bias);
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 0u);
  ASSERT_FALSE(before.empty());
  for (const auto & s : before) {
    expect_gyro(s, rad(1), rad(-2), rad(1));
  }

  auto after = rig.run(700, bias);
  EXPECT_TRUE(core.snapshot().gyro_bias.learned);
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  EXPECT_TRUE(core.snapshot().gyro_bias.standstill);
  expect_bias(core, bias);
  // Covariances are the node's business; the core only hands out corrected rates. Once the
  // window has closed every sample is corrected, on all three axes.
  const auto later = rig.run(500, bias);
  ASSERT_FALSE(later.empty());
  for (const auto & s : later) {
    expect_gyro(s, 0.0, 0.0, 0.0);
  }
}

TEST(GyroScale, IsAppliedAfterBiasSubtractionPerAxis)
{
  auto c = config();
  c.gyro_scale = {1.05, 0.9, 1.07};
  auto core = make_core(c);
  Rig rig(core);
  const Lsb bias{1, -2, 1};

  // Before the bias is learned: scale * raw.
  for (const auto & s : rig.run(500, bias)) {
    expect_gyro(s, 1.05 * rad(1), 0.9 * rad(-2), 1.07 * rad(1));
  }
  rig.run(3'000, bias);
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  // The bias is learned in raw units, not scaled ones.
  expect_bias(core, bias);
  // A real rotation of raw (bias + 30 LSB) on z is scale * (raw - bias), not scale * raw - bias.
  // It is above the guard, so it is not learned either.
  const auto turning = rig.run(200, {1, -2, 31});
  ASSERT_FALSE(turning.empty());
  for (const auto & s : turning) {
    expect_gyro(s, 0.0, 0.0, 1.07 * rad(30));
  }
  expect_bias(core, bias);
}

TEST(GyroScale, IsAppliedWithLearningDisabled)
{
  auto c = config();
  c.gyro_bias_enabled = false;
  c.gyro_scale = {1.0, 1.0, 1.07};
  auto core = make_core(c);
  Rig rig(core);
  const auto samples = rig.run(4'000, {1, -2, 10});
  ASSERT_FALSE(samples.empty());
  for (const auto & s : samples) {
    expect_gyro(s, rad(1), rad(-2), 1.07 * rad(10));
  }
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
}

TEST(GyroBias, EstimateIsTheWindowMean)
{
  auto core = make_core();
  Rig rig(core);
  // Alternating 2 and 0 LSB around a mean of 1 LSB.
  for (int i = 0; i < 160; ++i) {
    rig.run(20, {2, 0, 0});
    rig.run(20, {0, 0, 0});
  }
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {1, 0, 0}, rad(1) * 0.03);
}

TEST(GyroBias, UncorrectedAndFlaggedBeforeTheFirstEstimate)
{
  auto core = make_core();
  EXPECT_TRUE(core.snapshot().gyro_bias.enabled);
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  Rig rig(core);
  // Driving: wheel counts keep changing, so nothing is ever learned.
  const auto samples = rig.run(5'000, {3, 3, 3}, 5);
  ASSERT_FALSE(samples.empty());
  for (const auto & s : samples) {
    expect_gyro(s, rad(3), rad(3), rad(3));
  }
  const auto status = core.snapshot().gyro_bias;
  EXPECT_FALSE(status.learned);
  EXPECT_FALSE(status.standstill);
  EXPECT_EQ(status.windows_learned, 0u);
  EXPECT_EQ(status.guard_rejections, 0u);
}

TEST(GyroBias, RotationAboveTheGuardIsNotLearnedWhileTheWheelReadsZero)
{
  auto core = make_core();
  Rig rig(core);
  // Pivoting by hand: 0.033 rad/s about z is above the 0.02 guard; the encoder stays at 0.
  const auto samples = rig.run(8'000, {1, 0, 30});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 0u);
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  // One continuous rotation is one rejection, not one per sample.
  EXPECT_EQ(core.snapshot().gyro_bias.guard_rejections, 1u);
  for (const auto & s : samples) {
    expect_gyro(s, rad(1), 0.0, rad(30));
  }
  // The guard applies to every axis, in both directions.
  auto other = make_core();
  Rig rig2(other);
  rig2.run(8'000, {-25, 0, 0});
  EXPECT_FALSE(other.snapshot().gyro_bias.learned);
  auto third = make_core();
  Rig rig3(third);
  rig3.run(8'000, {0, 25, 0});
  EXPECT_FALSE(third.snapshot().gyro_bias.learned);
}

TEST(GyroBias, ALoneGuardBreachOnAnyAxisDiscardsTheWindowAndRestartsTheDwell)
{
  for (size_t axis = 0; axis < 3; ++axis) {
    auto core = make_core();
    Rig rig(core);
    rig.run(2'500, {1, 1, 1});  // dwell, then 1.5 s of an unfinished window
    EXPECT_FALSE(core.snapshot().gyro_bias.learned);
    Lsb breach{1, 1, 1};
    breach[axis] = (axis == 1 ? -40 : 40);  // one sample of real rotation, either direction
    rig.run(20, breach);
    EXPECT_EQ(core.snapshot().gyro_bias.guard_rejections, 1u) << axis;
    EXPECT_FALSE(core.snapshot().gyro_bias.standstill) << axis;
    // A fresh window of 5 LSB must give exactly 5: none of the earlier samples may remain.
    // The dwell starts over as well, so it takes dwell + window = 3 s from the breach.
    rig.run(2'800, {5, 5, 5});
    EXPECT_FALSE(core.snapshot().gyro_bias.learned) << axis;
    rig.run(400, {5, 5, 5});
    ASSERT_TRUE(core.snapshot().gyro_bias.learned) << axis;
    expect_bias(core, {5, 5, 5});
    EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  }
}

TEST(GyroBias, TheSlowTailOfATurnBelowTheGuardIsWaitedOutNotLearned)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(1'500, {1, 0, 0});  // at rest: dwell done, a window under way
  // Turned by hand on the spot with the encoder at zero: the rate decays through the guard
  // (18 LSB = 0.02 rad/s) and its tail lingers below it for 0.6 s, less than the 1 s dwell.
  for (const double z : {60.0, 45.0, 30.0, 22.0}) {
    rig.run(200, {1, 0, z});
  }
  EXPECT_EQ(core.snapshot().gyro_bias.guard_rejections, 1u);
  for (const double z : {15.0, 12.0, 9.0, 6.0}) {
    rig.run(150, {1, 0, z});
    EXPECT_FALSE(core.snapshot().gyro_bias.standstill) << z;
  }
  // Rest again. The dwell counts from the last breach, so the tail is waited out and the
  // window opens only 1 s after it; the window then needs 2 s. 0.6 s of tail plus 2.2 s of
  // rest is 2.8 s since the breach: too early (the window would have closed at 2.0 s if the
  // tail had opened it).
  rig.run(2'200, {1, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(400, {1, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  // Only rest samples: the tail (up to 15 LSB on z) is not in the estimate.
  expect_bias(core, {1, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
}

TEST(GyroBias, WheelMotionMidWindowDiscardsItAndRestartsTheDwell)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  rig.run(10, {5, 0, 0}, 2);  // two counts in one frame: motion
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  // Dwell 1 s + window 2 s must pass again.
  rig.run(2'800, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(400, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, WheelFrameThatIsNotAValidDeltaDiscardsTheWindow)
{
  for (const char state : {'E', 'M', 'B'}) {
    auto core = make_core();
    Rig rig(core);
    rig.run(2'500, {1, 0, 0});
    rig.wheel(0, state);
    rig.run(2'800, {5, 0, 0});
    EXPECT_FALSE(core.snapshot().gyro_bias.learned) << state;
    rig.run(500, {5, 0, 0});
    ASSERT_TRUE(core.snapshot().gyro_bias.learned) << state;
    expect_bias(core, {5, 0, 0});
  }
}

TEST(GyroBias, LostWheelFramesBreakTheConsecutiveRun)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  rig.drop_wheel_frames(1);
  rig.run(2'800, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(500, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, SilentWheelStreamDiscardsTheWindow)
{
  auto core = make_core();  // stale_timeout_ms is 500, the learner's own wheel gap 50 ms
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  // The wheel link goes silent while the IMU keeps streaming: standstill is unknown.
  rig.run_imu_only(6'000, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
}

TEST(GyroBias, WheelGapFarBelowTheStaleTimeoutDiscardsAWindowUnderWay)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});  // 1.5 s into the window
  // 200 ms with no wheel frames, then the same sequence continues: the stream is still "fresh"
  // by the 500 ms stale timeout, but the car could have moved in between.
  rig.run_imu_only(200, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  rig.run(2'800, {5, 0, 0});  // dwell + window restart when the frames return
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(400, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  // The 1.5 s of the earlier window did not leak into the estimate.
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, ALateWheelFrameWithinTheGapLimitDoesNotBreakStandstill)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(1'500, {1, 0, 0});
  rig.run_imu_only(20, {1, 0, 0});  // 30 ms between wheel frames, limit 50 ms
  rig.run(1'600, {1, 0, 0});
  EXPECT_TRUE(core.snapshot().gyro_bias.learned);
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
}

TEST(GyroBias, SecondWindowIsBlendedIntoTheRunningBias)
{
  auto core = make_core();  // blend 0.2
  Rig rig(core);
  rig.run(3'100, {1, 0, -3});
  ASSERT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  expect_bias(core, {1, 0, -3});
  // A count of motion discards the window under way, so the next one holds only 6 / 0 / -3
  // samples: bias = old + 0.2 * (mean - old).
  rig.run(10, {6, 0, -3}, 2);
  rig.run(3'300, {6, 0, -3});
  ASSERT_EQ(core.snapshot().gyro_bias.windows_learned, 2u);
  expect_bias(core, {2, 0, -3});
  rig.run(2'100, {6, 0, -3});
  ASSERT_EQ(core.snapshot().gyro_bias.windows_learned, 3u);
  expect_bias(core, {2.0 + 0.2 * (6.0 - 2.0), 0, -3}, 1e-9);
}

TEST(GyroBias, BannerKeepsTheBiasButRestartsTheWindow)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(3'100, {1, 0, 0});
  ASSERT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  rig.run(1'500, {5, 0, 0});  // a window under way
  rig.banner();
  // The bias still corrects from the first sample after the banner.
  const auto first = rig.run(40, {5, 0, 0});
  ASSERT_FALSE(first.empty());
  expect_gyro(first.front(), rad(4), 0.0, 0.0);
  // ...and the next estimate needs a whole new dwell and window.
  rig.run(2'800, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  expect_bias(core, {1, 0, 0});
  rig.run(500, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 2u);
  expect_bias(core, {1.8, 0, 0}, 1e-9);
}

TEST(GyroBias, LinkLossKeepsTheBiasButRestartsTheWindow)
{
  auto core = make_core();
  core.on_link_up(0);
  Rig rig(core);
  rig.run(3'100, {1, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  rig.run(1'500, {5, 0, 0});
  core.on_link_down();
  core.on_link_up(0);
  rig.banner();
  EXPECT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {1, 0, 0});
  rig.run(2'800, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  rig.run(500, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 2u);
}

TEST(GyroBias, OneCountOfJitterAtRestIsStillStandstill)
{
  auto core = make_core();  // at most 1 count per frame, at most 2 net over a window
  Rig rig(core);
  // The encoder flickers by a count and back, as seen on the car at rest.
  const auto flicker = [](int frame) {return frame % 10 == 0 ? 1 : frame % 10 == 5 ? -1 : 0;};
  rig.run_with(3'100, {1, 0, 0}, flicker);
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {1, 0, 0});
  // Strict zero tolerance would never have learned it.
  auto strict = config();
  strict.gyro_bias_standstill_max_delta_counts = 0;
  auto strict_core = make_core(strict);
  Rig strict_rig(strict_core);
  strict_rig.run_with(8'000, {1, 0, 0}, flicker);
  EXPECT_FALSE(strict_core.snapshot().gyro_bias.learned);
}

TEST(GyroBias, MoreThanTheToleratedCountsInOneFrameIsMotion)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  rig.run(10, {5, 0, 0}, 2);  // two counts in 10 ms
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  rig.run(2'800, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(400, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, SlowRollingThatAddsUpOverTheWindowIsNeverLearned)
{
  auto core = make_core();
  Rig rig(core);
  // One count every 400 ms: each frame is within the per-frame limit, but a 2 s window nets
  // 5 counts against the limit of 2.
  rig.run_with(12'000, {1, 0, 0}, [](int frame) {return frame % 40 == 39 ? 1 : 0;});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 0u);
}

TEST(GyroBias, ACreepWithinTheNetLimitIsStillStandstill)
{
  auto core = make_core();
  Rig rig(core);
  // One count per second: 2 counts in a 2 s window is at the limit, not above it.
  rig.run_with(3'400, {1, 0, 0}, [](int frame) {return frame % 100 == 50 ? 1 : 0;});
  EXPECT_TRUE(core.snapshot().gyro_bias.learned);
}

TEST(GyroBias, LinkLossWithoutABannerStartsOverEvenWithTheSequenceRunningOn)
{
  auto core = make_core();
  core.on_link_up(0);
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});  // dwell and 1.5 s of window
  core.on_link_down();
  core.on_link_up(0);  // reconnect; the firmware never rebooted, so no banner
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  rig.run(2'800, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(600, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, ForwardClockResyncKeepsTheBiasButStartsTheWindowOver)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(3'100, {1, 0, 0});
  ASSERT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  rig.run(1'500, {9, 0, 0});  // a second window under way
  rig.jump_clock(5'000'000);  // stale bytes then live ones: the ESP32 clock leaps 5 s ahead
  rig.run(20, {5, 0, 0});
  EXPECT_EQ(core.snapshot().resyncs, 1u);
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
  expect_bias(core, {1, 0, 0});
  rig.run(2'800, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 1u);
  rig.run(600, {5, 0, 0});
  EXPECT_EQ(core.snapshot().gyro_bias.windows_learned, 2u);
  // blend 0.2 of a pure 5 LSB window: the pre-jump samples are not in it.
  expect_bias(core, {1.0 + 0.2 * (5.0 - 1.0), 0, 0}, 1e-9);
}

TEST(GyroBias, BackwardClockJumpWithRestartedSequencesStartsTheWindowOver)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  rig.jump_clock(-50'000'000);  // the ESP32 rebooted and no banner was seen
  rig.restart_sequences();
  rig.run(2'800, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  rig.run(600, {5, 0, 0});
  ASSERT_TRUE(core.snapshot().gyro_bias.learned);
  expect_bias(core, {5, 0, 0});
}

TEST(GyroBias, BackwardClockJumpWithTheSequenceRunningOnLearnsNothingMixed)
{
  auto core = make_core();
  Rig rig(core);
  rig.run(2'500, {1, 0, 0});
  rig.jump_clock(-50'000'000);
  // The dwell is measured from before the jump, so it reads negative and nothing is learned
  // until the clock has caught up with it again.
  rig.run(10'000, {5, 0, 0});
  EXPECT_FALSE(core.snapshot().gyro_bias.learned);
  EXPECT_FALSE(core.snapshot().gyro_bias.standstill);
}

TEST(GyroBias, DisabledPublishesRawAndNeverLearns)
{
  auto c = config();
  c.gyro_bias_enabled = false;
  auto core = make_core(c);
  Rig rig(core);
  const auto samples = rig.run(8'000, {1, -2, 1});
  ASSERT_FALSE(samples.empty());
  for (const auto & s : samples) {
    expect_gyro(s, rad(1), rad(-2), rad(1));
  }
  const auto status = core.snapshot().gyro_bias;
  EXPECT_FALSE(status.enabled);
  EXPECT_FALSE(status.learned);
  EXPECT_FALSE(status.standstill);
  EXPECT_EQ(status.windows_learned, 0u);
  EXPECT_EQ(status.guard_rejections, 0u);
}

TEST(GyroBias, LearnsBeforeTheClockMapperIsReady)
{
  // Standstill is judged on ESP32 sample times, not on the host clock mapping.
  SensorBridgeCore core(config());  // default mapper: ten frames before anything publishes
  Rig rig(core);
  rig.run(3'100, {1, 0, 0});
  EXPECT_TRUE(core.snapshot().gyro_bias.learned);
}

// The drive firmware (vehicle_link) also streams telemetry. Its LEGACY_PWM banner is the
// expected one, a SENSORS banner is the wrong firmware.
SensorBridgeConfig drive_config()
{
  auto c = config();
  c.expected_firmware = ExpectedFirmware::LegacyPwm;
  return c;
}

TEST(SensorBridgeCoreDriveFirmware, LegacyPwmBannerIsAcceptedAndTelemetryPublishes)
{
  SensorBridgeCore core(drive_config(), instant());
  auto out = core.feed("READY,UAMC,1,LEGACY_PWM\n", 1 * kMs);
  EXPECT_TRUE(out.errors.empty());
  EXPECT_FALSE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::LegacyPwm);
  EXPECT_EQ(core.snapshot().banners, 1u);
  out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 2 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
  out = core.feed(frame("W1,1,2000,B,32,1000,0"), 3 * kMs);
  EXPECT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(core.snapshot().refused_frames, 0u);
}

TEST(SensorBridgeCoreDriveFirmware, SensorsBannerIsTheWrongFirmwareAndRefuses)
{
  SensorBridgeCore core(drive_config(), instant());
  auto out = core.feed("READY,UAMC,1,SENSORS\n", 1 * kMs);
  ASSERT_FALSE(out.errors.empty());
  EXPECT_NE(out.errors[0].find("LEGACY_PWM"), std::string::npos);
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::Sensors);
  out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 2 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().refused_frames, 1u);
  // The right firmware lifts the refusal.
  core.feed("READY,UAMC,1,LEGACY_PWM\n", 3 * kMs);
  EXPECT_FALSE(core.snapshot().refused);
  out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 4 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCoreDriveFirmware, PwmAttachFaultStillRefuses)
{
  SensorBridgeCore core(drive_config(), instant());
  const auto out = core.feed("FAULT,UAMC,1,PWM_ATTACH\n", 1 * kMs);
  EXPECT_FALSE(out.errors.empty());
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::PwmAttachFault);
}

TEST(SensorBridgeCoreDriveFirmware, FramesBeforeTheBannerAreDiscardedNotPublished)
{
  // Without a banner the frames may be stale bytes from an earlier session. The banner then
  // restarts the clock estimate, so nothing earlier could have been stamped correctly anyway.
  SensorBridgeCore core(drive_config(), instant());
  auto out = core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  out = core.feed(frame("W1,1,2000,B,32,1000,0"), 2 * kMs);
  EXPECT_TRUE(out.encoder.empty());
  EXPECT_EQ(core.snapshot().settle_discarded, 2u);
  EXPECT_EQ(core.snapshot().imu.accepted, 0u);
  EXPECT_EQ(core.snapshot().wheel.accepted, 0u);
  EXPECT_FALSE(core.snapshot().refused);
  core.feed("READY,UAMC,1,LEGACY_PWM\n", 3 * kMs);
  out = core.feed(frame("I1,2,3000,1,981,0,0,0,0,0"), 4 * kMs);
  EXPECT_EQ(out.imu.size(), 1u);
}

TEST(SensorBridgeCoreDriveFirmware, ANewLinkMustSeeTheBannerAgain)
{
  SensorBridgeCore core(drive_config(), instant());
  core.on_link_up(0);
  core.feed("READY,UAMC,1,LEGACY_PWM\n", 300 * kMs);
  EXPECT_EQ(core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 310 * kMs).imu.size(), 1u);
  core.on_link_down();
  // What was learned about the firmware stays visible while the link is down.
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::LegacyPwm);
  core.on_link_up(1000 * kMs);
  EXPECT_TRUE(core.feed(frame("I1,2,2000,1,981,0,0,0,0,0"), 1300 * kMs).imu.empty());
  EXPECT_EQ(core.snapshot().settle_discarded, 1u);
}

TEST(SensorBridgeCoreDriveFirmware, ARefusalSurvivesTheLinkGoingDown)
{
  SensorBridgeCore core(drive_config(), instant());
  core.feed("READY,UAMC,1,SENSORS\n", 1 * kMs);
  core.on_link_down();
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::Sensors);
}

TEST(SensorBridgeCoreDriveFirmware, SensorsModeIsUnchanged)
{
  // The default mode still publishes frames that arrive with no banner at all.
  SensorBridgeCore core(config(), instant());
  EXPECT_EQ(core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 1 * kMs).imu.size(), 1u);
  EXPECT_EQ(core.snapshot().settle_discarded, 0u);
}

}  // namespace
