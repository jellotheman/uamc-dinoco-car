// The encoder-only standstill rule behind /feedback/motion (IF-FEEDBACK, A6-phys D2).
#include <gtest/gtest.h>

#include <cmath>
#include <limits>

#include "motion_feedback.hpp"

using uamc::sensor_bridge::WheelEncoderOutput;
using uamc::sensor_bridge::WheelState;
using uamc::sensor_bridge::WheelTwistOutput;
using uamc::vehicle_link::motion_feedback_from_wheel;

namespace
{

WheelEncoderOutput wheel(WheelState state, bool rate_valid = true)
{
  WheelEncoderOutput e;
  e.stamp_steady_ns = 1'000'000'000;
  e.state = state;
  e.rate_valid = rate_valid;
  return e;
}

WheelTwistOutput twist(double linear_x)
{
  WheelTwistOutput t;
  t.stamp_steady_ns = 1'000'000'000;
  t.linear_x_mps = linear_x;
  return t;
}

TEST(MotionFeedbackTest, TrackingSampleGivesItsSpeed)
{
  const auto e = wheel(WheelState::Valid);
  const auto t = twist(0.12);
  const auto s = motion_feedback_from_wheel(e, &t);
  EXPECT_TRUE(s.valid);
  EXPECT_DOUBLE_EQ(s.speed_mps, 0.12);
  EXPECT_FALSE(s.reason.empty());
}

TEST(MotionFeedbackTest, StandstillIsValidWithExactlyZeroSpeed)
{
  const auto e = wheel(WheelState::Valid);
  const auto t = twist(0.0);
  const auto s = motion_feedback_from_wheel(e, &t);
  EXPECT_TRUE(s.valid);
  EXPECT_EQ(s.speed_mps, 0.0);
  EXPECT_FALSE(std::signbit(s.speed_mps));
}

TEST(MotionFeedbackTest, SpeedIsAMagnitudeWhateverTheDirection)
{
  // The authority only accepts speeds of at least zero; reversing is as fast as forward.
  const auto e = wheel(WheelState::Valid);
  const auto t = twist(-0.3);
  const auto s = motion_feedback_from_wheel(e, &t);
  EXPECT_TRUE(s.valid);
  EXPECT_DOUBLE_EQ(s.speed_mps, 0.3);
  const auto z = twist(-0.0);
  const auto sz = motion_feedback_from_wheel(e, &z);
  EXPECT_FALSE(std::signbit(sz.speed_mps));
}

TEST(MotionFeedbackTest, OnlyTrackingStateCountsAsMeasuredMotion)
{
  // Even with a (stale) twist at hand, a frame that is not a tracking sample says nothing.
  const auto t = twist(0.0);
  for (const auto state : {WheelState::Error, WheelState::MissingMagnet, WheelState::Baseline}) {
    const auto s = motion_feedback_from_wheel(wheel(state), &t);
    EXPECT_FALSE(s.valid) << static_cast<int>(state);
    EXPECT_EQ(s.speed_mps, 0.0);
    EXPECT_FALSE(s.reason.empty());
  }
  EXPECT_NE(
    motion_feedback_from_wheel(wheel(WheelState::Baseline), nullptr).reason,
    motion_feedback_from_wheel(wheel(WheelState::Error), nullptr).reason);
}

TEST(MotionFeedbackTest, TrackingFrameWithoutAContinuousRateIsUnknown)
{
  // A gap over 30 ms or a skipped sequence: no speed, which is not zero speed.
  const auto s = motion_feedback_from_wheel(wheel(WheelState::Valid, false), nullptr);
  EXPECT_FALSE(s.valid);
  EXPECT_EQ(s.speed_mps, 0.0);
  EXPECT_NE(s.reason.find("rate"), std::string::npos);
}

TEST(MotionFeedbackTest, NonFiniteSpeedIsInvalid)
{
  const auto e = wheel(WheelState::Valid);
  const auto t = twist(std::numeric_limits<double>::quiet_NaN());
  EXPECT_FALSE(motion_feedback_from_wheel(e, &t).valid);
  const auto inf = twist(std::numeric_limits<double>::infinity());
  EXPECT_FALSE(motion_feedback_from_wheel(e, &inf).valid);
}

}  // namespace
