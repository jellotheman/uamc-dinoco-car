#include <limits>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_practice/lane_steering.hpp"

namespace uamc
{
namespace
{
struct Point
{
  double x;
  double y;
};

const TrackingLimits limits{0.25, 0.50, 1.0};

std::optional<double> steer(
  const std::vector<Point> & reference, const TrackingLimits & config = limits)
{
  return lane_steering(reference, config, [](const Point & point) -> const Point & {return point;});
}

TEST(LaneSteering, InterpolatesAcrossLookahead)
{
  const auto steering = steer({{0.25, 0.25}, {0.75, 0.75}});

  ASSERT_TRUE(steering);
  EXPECT_NEAR(*steering, 0.463647609, 1e-9);
}

TEST(LaneSteering, UsesExactLookaheadPointAndKeepsStraightSteeringNeutral)
{
  EXPECT_EQ(steer({{0.25, 0.25}, {0.50, 0.0}, {0.75, 0.25}}), 0.0);
}

TEST(LaneSteering, ClampsBothSteeringDirections)
{
  const TrackingLimits narrow_limits{0.25, 0.50, 0.20};

  EXPECT_EQ(steer({{0.25, 0.25}, {0.75, 0.75}}, narrow_limits), 0.20);
  EXPECT_EQ(steer({{0.25, -0.25}, {0.75, -0.75}}, narrow_limits), -0.20);
}

TEST(LaneSteering, UsesLastPointWhenReferenceEndsBeforeLookahead)
{
  const auto steering = steer({{0.10, 0.0}, {0.20, 0.10}});

  ASSERT_TRUE(steering);
  EXPECT_NEAR(*steering, 0.785398163, 1e-9);
}

TEST(LaneSteering, UsesFirstPointWithoutExtrapolatingWhenItIsBeyondLookahead)
{
  const auto steering = steer({{0.75, -0.25}, {1.0, -0.30}});

  ASSERT_TRUE(steering);
  EXPECT_NEAR(*steering, -0.197395560, 1e-9);
}

TEST(LaneSteering, RejectsEmptyAndUnusableTarget)
{
  EXPECT_FALSE(steer({}));
  EXPECT_FALSE(steer({{0.0, 0.0}}));
  EXPECT_FALSE(steer({{-0.10, 0.0}}));
  EXPECT_FALSE(steer({{0.20, std::numeric_limits<double>::quiet_NaN()}}));
  EXPECT_FALSE(steer({{std::numeric_limits<double>::infinity(), 0.0}}));
}

TEST(LaneSteering, ReadsOnlyPointsNeededToFindLookahead)
{
  std::vector<Point> reference;
  for (int index = 1; index <= 4096; ++index) {
    reference.push_back({0.001 * index, 0.0});
  }

  int reads = 0;
  const auto steering = lane_steering(
    reference, limits, [&reads](const Point & point) -> const Point & {
      ++reads;
      return point;
    });
  EXPECT_EQ(steering, 0.0);
  EXPECT_LE(reads, 20);
}
}  // namespace
}  // namespace uamc
