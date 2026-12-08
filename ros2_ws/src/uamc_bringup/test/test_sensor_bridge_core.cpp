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
  c.accel_noise_sigma_m_s2 = {0.014, 0.020, 0.023};
  c.wheel_speed_sigma_mps = 0.01;
  c.wheel_speed_relative_sigma = 0.03;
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
  bad([](auto & c) {c.wheel_speed_sigma_mps = -0.1;});
  bad([](auto & c) {c.wheel_speed_relative_sigma = std::nan("");});
  bad([](auto & c) {c.stale_timeout_ms = 0;});
  bad([](auto & c) {c.max_line_bytes = 16;});
  bad([](auto & c) {c.settle_ms = -1;});
  bad([](auto & c) {c.settle_ms = 10001;});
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
