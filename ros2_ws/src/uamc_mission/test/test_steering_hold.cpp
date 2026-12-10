#include <gtest/gtest.h>

#include "uamc_mission/steering_hold.hpp"

namespace
{
constexpr std::int64_t MS = 1'000'000;
}

TEST(SteeringHold, HasNothingBeforeTheFirstSteering)
{
  uamc::SteeringHold hold;
  EXPECT_FALSE(hold.hold(1000 * MS, 0.35));
}

TEST(SteeringHold, GivesTheLastSteeringUntilTheTimeoutThenNothing)
{
  uamc::SteeringHold hold;
  hold.record(0.12, 1000 * MS);
  EXPECT_DOUBLE_EQ(*hold.hold(1000 * MS, 0.35), 0.12);
  EXPECT_DOUBLE_EQ(*hold.hold(1350 * MS, 0.35), 0.12);
  EXPECT_FALSE(hold.hold(1351 * MS, 0.35));
}

TEST(SteeringHold, FollowsTheNewestSteeringAndIgnoresAClockThatWentBack)
{
  uamc::SteeringHold hold;
  hold.record(0.12, 1000 * MS);
  hold.record(-0.05, 1100 * MS);
  EXPECT_DOUBLE_EQ(*hold.hold(1200 * MS, 0.35), -0.05);
  EXPECT_FALSE(hold.hold(900 * MS, 0.35));
}

TEST(SteeringHold, ResetForgetsIt)
{
  uamc::SteeringHold hold;
  hold.record(0.12, 1000 * MS);
  hold.reset();
  EXPECT_FALSE(hold.hold(1001 * MS, 0.35));
}
