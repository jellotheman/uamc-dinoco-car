#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <cstdlib>
#include <cstdio>
#include <fstream>
#include <sstream>
#include <string>
#include <vector>

#include "clock_mapper.hpp"
#include "esp32_protocol.hpp"
#include "telemetry_decoder.hpp"

using namespace uamc::sensor_bridge;

namespace
{

std::string frame(const std::string & payload)
{
  char crc[8];
  std::snprintf(crc, sizeof(crc), ",%04X\n", uamc::physical_adapter::crc16_ccitt_false(payload));
  return payload + crc;
}

template<typename T>
const T * as(const DecodeResult & r) { return std::get_if<T>(&r); }

TEST(TelemetryDecoder, ValidImuFrameYieldsScaledAccelAndGyro)
{
  TelemetryDecoder d;
  auto r = d.decode(frame("I1,7,123456,1,981,-50,200,900,-1800,45"), 42);
  const auto * imu = as<ImuSample>(r);
  ASSERT_NE(imu, nullptr);
  EXPECT_EQ(imu->sequence, 7u);
  EXPECT_EQ(imu->esp32_us, 123456);
  EXPECT_EQ(imu->host_receipt_ns, 42);
  ASSERT_TRUE(imu->accel_m_s2.has_value());
  EXPECT_NEAR((*imu->accel_m_s2)[0], 9.81, 1e-12);
  EXPECT_NEAR((*imu->accel_m_s2)[1], -0.50, 1e-12);
  EXPECT_NEAR((*imu->gyro_rad_s)[1], -2.0, 1e-12);
  EXPECT_NEAR((*imu->gyro_rad_s)[2], 0.05, 1e-12);
}


TEST(TelemetryDecoder, InvalidImuFrameHasNoMeasurement)
{
  TelemetryDecoder d;
  auto r = d.decode(frame("I1,1,2000,0,0,0,0,0,0,0"), 1);
  const auto * imu = as<ImuSample>(r);
  ASSERT_NE(imu, nullptr);
  EXPECT_FALSE(imu->valid);
  EXPECT_FALSE(imu->accel_m_s2.has_value());
  EXPECT_FALSE(imu->gyro_rad_s.has_value());
}

WheelSample wheel(TelemetryDecoder & d, const std::string & payload)
{
  auto r = d.decode(frame(payload), 0);
  const auto * w = as<WheelSample>(r);
  EXPECT_NE(w, nullptr) << payload;
  return w ? *w : WheelSample{};
}

TEST(TelemetryDecoder, WheelRateOnlyFromConsecutiveValidFrames)
{
  TelemetryDecoder d;
  auto b = wheel(d, "W1,10,100000,B,32,1000,0");
  EXPECT_EQ(b.state, 'B');
  EXPECT_FALSE(b.delta_counts.has_value());
  EXPECT_FALSE(b.shaft_rad_s.has_value());
  EXPECT_EQ(*b.raw_counts, 1000);
  EXPECT_EQ(*b.magnet_status, 32);
  auto v = wheel(d, "W1,11,110000,V,32,1010,10");
  ASSERT_TRUE(v.shaft_rad_s.has_value());
  // 10 counts of 4096 per rev in 10 ms: 10/4096 * 2*pi / 0.01
  EXPECT_NEAR(*v.shaft_rad_s, 1.5339807878856412, 1e-9);
  EXPECT_EQ(*v.delta_counts, 10);
  // Sequence gap: no rate, baseline moves on.
  EXPECT_FALSE(wheel(d, "W1,13,130000,V,32,1020,10").shaft_rad_s.has_value());
  EXPECT_TRUE(wheel(d, "W1,14,140000,V,32,1030,10").shaft_rad_s.has_value());
}

TEST(TelemetryDecoder, ThirtyMillisecondContinuityBreak)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,100,0");
  EXPECT_TRUE(wheel(d, "W1,2,30000,V,32,101,1").shaft_rad_s.has_value());
  EXPECT_FALSE(wheel(d, "W1,3,60001,V,32,102,1").shaft_rad_s.has_value());
  EXPECT_FALSE(wheel(d, "W1,4,60001,V,32,103,1").shaft_rad_s.has_value());  // dt == 0
  EXPECT_FALSE(wheel(d, "W1,5,50000,V,32,104,1").shaft_rad_s.has_value());  // clock went back
}

TEST(TelemetryDecoder, SequenceWrapsAt32Bits)
{
  TelemetryDecoder d;
  wheel(d, "W1,4294967295,1000,B,32,10,0");
  EXPECT_TRUE(wheel(d, "W1,0,11000,V,32,11,1").shaft_rad_s.has_value());
}

TEST(TelemetryDecoder, AngleWrapsAtFullRevolution)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,4095,0");
  auto v = wheel(d, "W1,2,10000,V,32,1,2");
  EXPECT_TRUE(v.shaft_rad_s.has_value());
}

TEST(TelemetryDecoder, ErrorAndMagnetStatesCarryNoRateAndClearBaseline)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,100,0");
  auto e = wheel(d, "W1,2,10000,E,-1,-1,0");
  EXPECT_EQ(e.state, 'E');
  EXPECT_FALSE(e.magnet_status.has_value());
  EXPECT_FALSE(e.raw_counts.has_value());
  EXPECT_FALSE(e.shaft_rad_s.has_value());
  EXPECT_FALSE(wheel(d, "W1,3,20000,V,32,101,1").shaft_rad_s.has_value());  // baseline cleared
  wheel(d, "W1,4,30000,B,32,101,0");
  auto m = wheel(d, "W1,5,40000,M,0,0,0");
  EXPECT_EQ(m.state, 'M');
  EXPECT_FALSE(m.delta_counts.has_value());
  EXPECT_FALSE(wheel(d, "W1,6,50000,V,32,5,1").shaft_rad_s.has_value());
}


TEST(TelemetryDecoder, RejectionsClearBaseline)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,100,0");
  std::string bad = frame("W1,2,10000,V,32,101,1");
  bad[bad.size() - 2] = bad[bad.size() - 2] == '0' ? '1' : '0';
  auto r = d.decode(bad, 5);
  ASSERT_NE(as<Rejected>(r), nullptr);
  EXPECT_EQ(as<Rejected>(r)->reason, Rejected::Reason::BadCrc);
  EXPECT_FALSE(wheel(d, "W1,3,20000,V,32,102,1").shaft_rad_s.has_value());

  wheel(d, "W1,4,30000,B,32,200,0");
  r = d.decode(frame("W1,5,40000,V,32,210,5"), 0);  // delta disagrees with angles
  ASSERT_NE(as<Rejected>(r), nullptr);
  EXPECT_EQ(as<Rejected>(r)->reason, Rejected::Reason::WheelDeltaMismatch);
  EXPECT_FALSE(wheel(d, "W1,6,50000,V,32,211,1").shaft_rad_s.has_value());
}

TEST(TelemetryDecoder, MalformedFramesAreRejectedWithReason)
{
  TelemetryDecoder d;
  const char * bad_fields[] = {
    "I1,1,10,2,0,0,0,0,0,0", "I1,1,10,1,40000,0,0,0,0,0", "I1,1,10,1,0,0,0,0,0",
    "W1,1,10,X,0,0,0", "W1,1,10,V,32,4096,0", "W1,1,10,V,32,10,2048", "W1,1,10,B,32,10,1",
    "W1,1,10,V,0,10,1", "W1,1,10,M,32,10,0", "W1,1,10,V,5,10,1", "W1,1,10,E,0,0,0",
    "W1,1,10,V,32,10", "W1,1,10,V,32,10,1,9", "W1,1,10,V,32,x,1"};
  for (const char * p : bad_fields) {
    auto r = d.decode(frame(p), 0);
    ASSERT_NE(as<Rejected>(r), nullptr) << p;
    EXPECT_EQ(as<Rejected>(r)->reason, Rejected::Reason::BadFields) << p;
  }
  const char * bad_header[] = {"I1,4294967296,10,1,0,0,0,0,0,0", "I1,-1,10,1,0,0,0,0,0,0",
                               "W1,1,-5,B,32,10,0", "I1,,10,1,0,0,0,0,0,0"};
  for (const char * p : bad_header) {
    auto r = d.decode(frame(p), 0);
    ASSERT_NE(as<Rejected>(r), nullptr) << p;
    EXPECT_EQ(as<Rejected>(r)->reason, Rejected::Reason::BadHeader) << p;
  }
  for (const char * p : {"I1,1,10,1,0,0,0,0,0,0,ABCD", "I1,1,10,1,0,0,0,0,0,0,12", "W1,1", "I1,"}) {
    auto r = d.decode(p, 0);
    ASSERT_NE(as<Rejected>(r), nullptr) << p;
    EXPECT_EQ(as<Rejected>(r)->reason, Rejected::Reason::BadCrc) << p;
  }
}

TEST(TelemetryDecoder, BannersAreEventsAndResetBaseline)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,100,0");
  auto r = d.decode("READY,UAMC,1,SENSORS\r\n", 9);
  ASSERT_NE(as<BannerEvent>(r), nullptr);
  EXPECT_EQ(as<BannerEvent>(r)->kind, BannerEvent::Kind::Sensors);
  EXPECT_EQ(as<BannerEvent>(r)->host_receipt_ns, 9);
  EXPECT_FALSE(wheel(d, "W1,2,10000,V,32,101,1").shaft_rad_s.has_value());
  EXPECT_EQ(as<BannerEvent>(d.decode("READY,UAMC,1,LEGACY_PWM", 0))->kind,
            BannerEvent::Kind::LegacyPwm);
  EXPECT_EQ(as<BannerEvent>(d.decode("FAULT,UAMC,1,PWM_ATTACH", 0))->kind,
            BannerEvent::Kind::PwmAttachFault);
}

TEST(TelemetryDecoder, BootNoiseIsIgnoredAndKeepsBaseline)
{
  TelemetryDecoder d;
  wheel(d, "W1,1,0,B,32,100,0");
  EXPECT_NE(as<Ignored>(d.decode("ets Jun  8 2016 00:22:57", 0)), nullptr);
  EXPECT_NE(as<Ignored>(d.decode("", 0)), nullptr);
  EXPECT_TRUE(wheel(d, "W1,2,10000,V,32,101,1").shaft_rad_s.has_value());
}

// Parity with uamc_firmware/capture.py: the transcript and expected files are
// generated from the reference Decoder by data/gen_sensor_decoder_fixture.py.
std::string num(const std::optional<double> & v)
{
  if (!v) {
    return "-";
  }
  char b[40];
  std::snprintf(b, sizeof(b), "%.17g", *v);
  return b;
}

std::string num(const std::optional<int> & v)
{
  return v ? std::to_string(*v) : "-";
}

std::string describe(const DecodeResult & r)
{
  if (as<Ignored>(r)) {
    return "ignored";
  }
  if (as<Rejected>(r)) {
    return "rejected";
  }
  if (const auto * b = as<BannerEvent>(r)) {
    const char * names[] = {"sensors", "legacy_pwm", "pwm_attach_fault"};
    return std::string("banner ") + names[static_cast<int>(b->kind)];
  }
  if (const auto * i = as<ImuSample>(r)) {
    std::string out = "imu " + std::to_string(i->sequence) + " " + std::to_string(i->esp32_us) +
      " " + std::to_string(int(i->valid));
    for (int k = 0; k < 6; ++k) {
      const auto & a = k < 3 ? i->accel_m_s2 : i->gyro_rad_s;
      out += " " + (a ? num(std::optional<double>((*a)[k % 3])) : std::string("-"));
    }
    return out;
  }
  const auto & w = std::get<WheelSample>(r);
  return "wheel " + std::to_string(w.sequence) + " " + std::to_string(w.esp32_us) + " " +
         std::string(1, w.state) + " " + num(w.magnet_status) + " " + num(w.raw_counts) + " " +
         num(w.delta_counts) + " " + num(w.shaft_rad_s);
}

std::vector<std::string> tokens(const std::string & s)
{
  std::istringstream in(s);
  std::vector<std::string> out;
  for (std::string t; in >> t;) {
    out.push_back(t);
  }
  return out;
}

TEST(TelemetryDecoder, MatchesCaptureDecoderOnSharedTranscript)
{
  std::ifstream transcript(std::string(SENSOR_TEST_DATA_DIR) + "/sensor_decoder_transcript.txt");
  std::ifstream expected(std::string(SENSOR_TEST_DATA_DIR) + "/sensor_decoder_expected.txt");
  ASSERT_TRUE(transcript.good());
  ASSERT_TRUE(expected.good());
  TelemetryDecoder d;
  int n = 0;
  for (std::string line, want; std::getline(transcript, line) && std::getline(expected, want);
    ++n)
  {
    const auto got = tokens(describe(d.decode(line + "\r\n", n)));
    const auto exp = tokens(want);
    ASSERT_EQ(got.size(), exp.size()) << "line " << n << ": " << line;
    for (size_t k = 0; k < got.size(); ++k) {
      char * end_g = nullptr;
      char * end_e = nullptr;
      const double g = std::strtod(got[k].c_str(), &end_g);
      const double e = std::strtod(exp[k].c_str(), &end_e);
      if (*end_g == 0 && *end_e == 0 && got[k] != "-") {
        EXPECT_NEAR(g, e, 1e-9 * std::max(1.0, std::fabs(e))) << "line " << n << " token " << k;
      } else {
        EXPECT_EQ(got[k], exp[k]) << "line " << n << ": " << line;
      }
    }
  }
  EXPECT_GT(n, 50);
}

// ---------------------------------------------------------------- clock mapper

constexpr int64_t kMs = 1'000'000;

// Ready after one observation, for tests about the mapping rather than readiness.
ClockMapperConfig one_observation()
{
  ClockMapperConfig c;
  c.min_observations = 1;
  return c;
}

TEST(ClockMapper, NotReadyUntilMinimumObservations)
{
  ClockMapper m;
  const int needed = ClockMapperConfig{}.min_observations;
  ASSERT_GE(needed, 10);
  EXPECT_FALSE(m.ready());
  EXPECT_FALSE(m.map(1000).has_value());
  for (int i = 0; i < needed - 1; ++i) {
    m.observe(1000 + i * 10'000, 5 * kMs + i * 10 * kMs);
    EXPECT_FALSE(m.ready()) << i;
    EXPECT_FALSE(m.map(1000).has_value()) << i;
  }
  m.observe(1000 + (needed - 1) * 10'000, 5 * kMs + (needed - 1) * 10 * kMs);
  EXPECT_TRUE(m.ready());
}

TEST(ClockMapper, ReadinessIsLostAndRelearnedAfterAReset)
{
  ClockMapperConfig c;
  c.min_observations = 3;
  ClockMapper m(c);
  for (int i = 0; i < 3; ++i) {m.observe(i * 10'000, i * 10 * kMs);}
  EXPECT_TRUE(m.ready());
  m.observe(0, 100 * kMs);  // backwards ESP32 clock
  EXPECT_FALSE(m.ready());
  m.observe(10'000, 110 * kMs);
  m.observe(20'000, 120 * kMs);
  EXPECT_TRUE(m.ready());
}

TEST(ClockMapper, ConstantLatencyMapsToReceiptMinusLatency)
{
  ClockMapper m(one_observation());
  const int64_t boot_host = 10'000 * kMs, latency = 3 * kMs;
  for (int i = 0; i < 100; ++i) {
    const int64_t us = 1'000'000 + i * 10'000;
    m.observe(us, boot_host + us * 1000 + latency);
  }
  // true acquisition = boot_host + us*1000; mapped = that + latency (min envelope)
  EXPECT_EQ(*m.map(2'000'000), boot_host + 2'000'000 * 1000 + latency);
}

TEST(ClockMapper, JitterTracksMinimumLatency)
{
  ClockMapper m(one_observation());
  const int64_t boot_host = 500 * kMs;
  const int64_t lat[] = {9 * kMs, 4 * kMs, 7 * kMs, 2 * kMs, 8 * kMs, 3 * kMs};
  for (int i = 0; i < 60; ++i) {
    const int64_t us = i * 10'000;
    m.observe(us, boot_host + us * 1000 + lat[i % 6]);
  }
  EXPECT_EQ(*m.map(0), boot_host + 2 * kMs);
}

TEST(ClockMapper, WindowSlidesToFollowDrift)
{
  ClockMapper m(one_observation());  // 5 s window
  // Host clock runs 100 ppm fast relative to the ESP32 over 60 s.
  for (int i = 0; i < 6000; ++i) {
    const int64_t us = i * 10'000;
    const int64_t host = static_cast<int64_t>(us * 1000 * 1.0001) + 2 * kMs;
    m.observe(us, host + (i % 7) * kMs);
  }
  const int64_t us = 59'990'000;
  const int64_t expected = static_cast<int64_t>(us * 1000 * 1.0001) + 2 * kMs;
  // Offset follows drift to within one window's worth of drift (0.5 ms).
  EXPECT_NEAR(static_cast<double>(*m.map(us)), static_cast<double>(expected), 0.6e6);
}

TEST(ClockMapper, ResetClearsAndRelearns)
{
  ClockMapper m(one_observation());
  m.observe(1000, 1000 * 1000 + 1 * kMs);
  m.reset();
  EXPECT_FALSE(m.ready());
  m.observe(1000, 777 * kMs);
  EXPECT_EQ(*m.map(1000), 777 * kMs);
}

TEST(ClockMapper, BackwardsEsp32ClockRelearns)
{
  ClockMapper m(one_observation());
  m.observe(50'000'000, 50'000 * kMs + 1 * kMs);
  m.observe(50'010'000, 50'010 * kMs + 1 * kMs);
  // ESP32 reboots without a banner seen: clock restarts near zero.
  m.observe(20'000, 51'000 * kMs + 4 * kMs);
  EXPECT_EQ(*m.map(20'000), 51'000 * kMs + 4 * kMs);
  m.observe(30'000, 51'010 * kMs + 4 * kMs);
  EXPECT_EQ(*m.map(30'000), 51'010 * kMs + 4 * kMs);
}

TEST(ClockMapper, LongSilenceRelearns)
{
  ClockMapper m(one_observation());
  m.observe(0, 1 * kMs);                       // offset 1 ms
  m.observe(10'000, 10 * kMs + 1 * kMs);
  // 3 s of silence, then a sample whose offset is 5 ms (lower envelope would
  // otherwise stay stuck at the stale 1 ms).
  m.observe(3'000'000, 3'000 * kMs + 5 * kMs);
  EXPECT_EQ(*m.map(3'000'000), 3'000 * kMs + 5 * kMs);
}

}  // namespace
