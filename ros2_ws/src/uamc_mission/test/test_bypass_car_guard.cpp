#include <gtest/gtest.h>

#include <cmath>
#include <optional>
#include <vector>

#include "uamc_mission/bypass_car_guard.hpp"

namespace uamc
{
namespace
{
const CarReach kReach{2.85, 0.475, 0.015};

const char * refusal(std::vector<ObjectSighting> objects)
{
  return bypass_car_refusal(std::move(objects), kReach);
}
}  // namespace

TEST(BypassCarGuard, NoCurrentObservationWaits)
{
  EXPECT_STREQ(bypass_car_refusal(std::nullopt, kReach), kObjectsMissing);
}

TEST(BypassCarGuard, ACarAheadThatCannotBeClassedAsStaticIsNotBypassed)
{
  EXPECT_STREQ(refusal({{true, 1.2, 0.05, false, 0.0}}), kCarNotBypassed);
  EXPECT_STREQ(refusal({{true, 1.2, 0.0, true, 0.10}}), kCarNotBypassed);
  EXPECT_STREQ(refusal({{true, std::nan(""), 0.0, true, 0.0}}), kCarNotBypassed);
}

TEST(BypassCarGuard, AStillCarWithAValidVelocityMayBePassed)
{
  EXPECT_EQ(refusal({{true, 1.2, 0.0, true, 0.0}}), nullptr);
}

TEST(BypassCarGuard, NothingOrAPedestrianOrACarOutOfReachIsNoRefusal)
{
  EXPECT_EQ(refusal({}), nullptr);
  EXPECT_EQ(refusal({{false, 1.2, 0.0, false, 0.0}}), nullptr);
  EXPECT_EQ(refusal({{true, 3.5, 0.0, false, 0.0}}), nullptr);
  EXPECT_EQ(refusal({{true, 1.0, 0.8, false, 0.0}}), nullptr);
  EXPECT_EQ(refusal({{true, -0.5, 0.0, false, 0.0}}), nullptr);
}
}  // namespace uamc
