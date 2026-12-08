#include <gtest/gtest.h>

#include <cmath>
#include <cstdio>
#include <stdexcept>
#include <string>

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

SensorBridgeConfig config()
{
  SensorBridgeConfig c;
  c.serial_device = "/dev/null";
  return c;
}

TEST(SensorBridgeConfig, DefaultsValidate)
{
  EXPECT_NO_THROW(config().validate());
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
  bad([](auto & c) {c.wheel_counts_per_turn = 1024;});
  bad([](auto & c) {c.gyro_noise_sigma_rad_s[1] = 0.0;});
  bad([](auto & c) {c.accel_noise_sigma_m_s2[2] = -1.0;});
  bad([](auto & c) {c.wheel_speed_sigma_mps = -0.1;});
  bad([](auto & c) {c.wheel_speed_relative_sigma = std::nan("");});
  bad([](auto & c) {c.stale_timeout_ms = 0;});
  bad([](auto & c) {c.max_line_bytes = 16;});
}

TEST(SensorBridgeCore, ImuSampleIsScaledAndStampedAtSampleTime)
{
  SensorBridgeCore core(config());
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
  SensorBridgeCore core(config());
  auto out = core.feed(frame("I1,1,1000,0,0,0,0,0,0,0"), 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().imu.accepted, 1u);
  EXPECT_EQ(core.snapshot().imu.published, 0u);
}

TEST(SensorBridgeCore, WheelSpeedUsesForwardSignAndUnits)
{
  SensorBridgeCore core(config());  // sign -1, 1.4551e-5 m/count
  core.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  auto out = core.feed(frame("W1,11,110000,V,32,990,-10"), 1'010 * kMs);
  // -10 counts in 10 ms is -1000 counts/s; the sign flips it to forward.
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_NEAR(out.twist[0].linear_x_mps, 1000.0 * 1.4551e-5, 1e-9);
  EXPECT_EQ(out.twist[0].stamp_steady_ns, 1'010 * kMs);
  // sigma = 0.01 + 0.03 * 0.014551
  const double sigma = 0.01 + 0.03 * 0.014551;
  EXPECT_NEAR(out.twist[0].variance_x, sigma * sigma, 1e-9);

  auto c = config();
  c.wheel_forward_sign = 1;
  SensorBridgeCore plus(c);
  plus.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  out = plus.feed(frame("W1,11,110000,V,32,990,-10"), 1'010 * kMs);
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_NEAR(out.twist[0].linear_x_mps, -1000.0 * 1.4551e-5, 1e-9);
}

TEST(SensorBridgeCore, EncoderTopicCarriesEveryWheelFrameAndGapCount)
{
  SensorBridgeCore core(config());
  auto out = core.feed(frame("W1,10,100000,B,32,1000,0"), 1'000 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, 'B');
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
  EXPECT_EQ(out.encoder[0].sequence_gaps, 0u);

  // Two frames lost.
  out = core.feed(frame("W1,14,140000,V,32,1040,30"), 1'040 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].sequence_gaps, 1u);
  EXPECT_FALSE(out.encoder[0].rate_valid);  // decoder rule: not consecutive
  EXPECT_TRUE(out.twist.empty());
  EXPECT_EQ(core.snapshot().wheel.missing_frames, 2u);
}

TEST(SensorBridgeCore, ErrorAndMagnetFramesAreRecordedWithAbsentValues)
{
  SensorBridgeCore core(config());
  auto out = core.feed(frame("W1,1,1000,E,-1,-1,0"), 1 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, 'E');
  EXPECT_EQ(out.encoder[0].magnet_status, -1);
  EXPECT_EQ(out.encoder[0].raw_counts, -1);
  EXPECT_FALSE(out.encoder[0].delta_valid);
  EXPECT_TRUE(out.twist.empty());
  out = core.feed(frame("W1,2,2000,M,0,0,0"), 2 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].state, 'M');
  EXPECT_EQ(out.encoder[0].magnet_status, 0);
  EXPECT_EQ(out.encoder[0].raw_counts, 0);
}

TEST(SensorBridgeCore, CrcErrorIsCountedAndNothingPublished)
{
  SensorBridgeCore core(config());
  std::string bad = frame("I1,1,1000,1,981,0,0,0,0,0");
  bad[bad.size() - 3] = bad[bad.size() - 3] == '0' ? '1' : '0';
  auto out = core.feed(bad, 1 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().crc_rejects, 1u);
}

TEST(SensorBridgeCore, LinesAssembleAcrossChunksAndShareNoState)
{
  SensorBridgeCore core(config());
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
  SensorBridgeCore core(c);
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
  SensorBridgeCore core(config());
  core.feed(frame("W1,10,5000000,B,32,1000,0"), 1'000 * kMs);
  auto out = core.feed("READY,UAMC,1,SENSORS\n", 2'000 * kMs);
  EXPECT_TRUE(out.imu.empty());
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::Sensors);
  EXPECT_EQ(core.snapshot().banners, 1u);
  // The ESP32 rebooted: its clock restarts near zero, sequence restarts.
  out = core.feed(frame("W1,0,100000,B,32,1000,0"), 2'100 * kMs);
  ASSERT_EQ(out.encoder.size(), 1u);
  EXPECT_EQ(out.encoder[0].stamp_steady_ns, 2'100 * kMs);
  EXPECT_EQ(out.encoder[0].sequence_gaps, 0u);
  out = core.feed(frame("W1,1,110000,V,32,1010,10"), 2'110 * kMs);
  ASSERT_EQ(out.twist.size(), 1u);
  EXPECT_EQ(out.twist[0].stamp_steady_ns, 2'110 * kMs);
}

TEST(SensorBridgeCore, LegacyPwmBannerRefusesAllFurtherOutput)
{
  SensorBridgeCore core(config());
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
  SensorBridgeCore core(config());
  auto out = core.feed("FAULT,UAMC,1,PWM_ATTACH\n", 1 * kMs);
  EXPECT_FALSE(out.errors.empty());
  EXPECT_TRUE(core.snapshot().refused);
  EXPECT_EQ(core.snapshot().firmware, FirmwareKind::PwmAttachFault);
}

TEST(SensorBridgeCore, StaleWhenSilentOrLinkDown)
{
  SensorBridgeCore core(config());
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 0));  // never received
  core.on_link_up();
  core.feed(frame("I1,1,1000,1,981,0,0,0,0,0"), 1'000 * kMs);
  EXPECT_FALSE(core.stream_stale(core.snapshot().imu, 1'400 * kMs));
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 1'501 * kMs));
  core.on_link_down();
  EXPECT_FALSE(core.snapshot().link_up);
  EXPECT_TRUE(core.stream_stale(core.snapshot().imu, 1'001 * kMs));
}

}  // namespace
