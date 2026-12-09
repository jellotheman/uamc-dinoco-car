#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_tracking/lane_steering.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
namespace
{
constexpr const char * PURE_PURSUIT = "uamc_tracking/PurePursuitTracker";
constexpr std::int64_t NOW_NS = 10'000'000'000;
const TrackerConfig config{"lane", 0.232, 0.60, 0.50, 0.35};

ReferencePath path(std::vector<ReferencePose> poses)
{
  ReferencePath reference;
  reference.stamp_ns = NOW_NS;
  reference.id = 1;
  reference.poses = std::move(poses);
  return reference;
}

ReferencePath line(double slope, double lateral)
{
  std::vector<ReferencePose> poses;
  for (double x = 0.35; x <= 1.0001; x += 0.05) {
    poses.push_back({x, lateral + slope * x, 0.0});
  }
  return path(std::move(poses));
}

TrackerState state()
{
  TrackerState result;
  result.stamp_ns = NOW_NS;
  return result;
}

// Implementations under the contract. A later tracker adds its class name.
class TrackerContract : public ::testing::TestWithParam<std::string>
{
protected:
  void SetUp() override {tracker_ = load_tracker(GetParam(), config);}
  TrackResult track(const ReferencePath & reference, TrackerState s = state())
  {
    return tracker_->track(reference, 0.16, s);
  }
  std::shared_ptr<Tracker> tracker_;
};

TEST_P(TrackerContract, StraightPathGivesZeroSteering)
{
  const auto result = track(line(0.0, 0.0));
  ASSERT_TRUE(result.steering);
  EXPECT_EQ(result.steering->steering_rad, 0.0);
  EXPECT_EQ(result.steering->curvature, 0.0);
  EXPECT_FALSE(result.steering->saturated);
}

TEST_P(TrackerContract, PathCurvingLeftSteersLeftAndRightSteersRight)
{
  const auto left = track(line(0.2, 0.0));
  const auto right = track(line(-0.2, 0.0));
  ASSERT_TRUE(left.steering && right.steering);
  EXPECT_GT(left.steering->steering_rad, 0.0);
  EXPECT_GT(left.steering->curvature, 0.0);
  EXPECT_LT(right.steering->steering_rad, 0.0);
  EXPECT_LT(right.steering->curvature, 0.0);
}

TEST_P(TrackerContract, LateralOffsetSteersBack)
{
  const auto left_of_car = track(line(0.0, 0.10));
  const auto right_of_car = track(line(0.0, -0.10));
  ASSERT_TRUE(left_of_car.steering && right_of_car.steering);
  EXPECT_GT(left_of_car.steering->steering_rad, 0.0);
  EXPECT_LT(right_of_car.steering->steering_rad, 0.0);
}

TEST_P(TrackerContract, ReverseReferenceCannotBeTracked)
{
  auto reference = line(0.0, 0.0);
  reference.direction = Direction::Reverse;
  const auto result = track(reference);
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::Unsupported);
  EXPECT_FALSE(result.failure->reason.empty());
}

TEST_P(TrackerContract, StaleReferenceCannotBeTracked)
{
  auto stale = state();
  stale.stamp_ns = NOW_NS + 400'000'000;
  const auto result = track(line(0.0, 0.0), stale);
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::StaleReference);

  auto fresh = state();
  fresh.stamp_ns = NOW_NS + 350'000'000;
  EXPECT_TRUE(track(line(0.0, 0.0), fresh).steering);
}

TEST_P(TrackerContract, EmptyReferenceCannotBeTracked)
{
  const auto result = track(path({}));
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::NoReference);
}

TEST_P(TrackerContract, SteeringNeverExceedsTheClamp)
{
  // A reference ending 0.25 m ahead and 0.25 m aside needs more than the clamp.
  const auto left = track(path({{0.15, 0.0, 0.0}, {0.25, 0.25, 0.0}}));
  const auto right = track(path({{0.15, 0.0, 0.0}, {0.25, -0.25, 0.0}}));
  ASSERT_TRUE(left.steering && right.steering);
  EXPECT_EQ(left.steering->steering_rad, config.max_steering_rad);
  EXPECT_TRUE(left.steering->saturated);
  EXPECT_EQ(right.steering->steering_rad, -config.max_steering_rad);
  EXPECT_TRUE(right.steering->saturated);
}

INSTANTIATE_TEST_SUITE_P(Trackers, TrackerContract, ::testing::Values(std::string(PURE_PURSUIT)));

TEST(PurePursuitTracker, WantsTheBodyFrame)
{
  EXPECT_EQ(load_tracker(PURE_PURSUIT, config)->reference_frame(), ReferenceFrame::Body);
}

TEST(PurePursuitTracker, MatchesDirectLaneSteeringExactly)
{
  const TrackingLimits limits{config.wheelbase_m, config.lookahead_m, config.max_steering_rad};
  const std::vector<std::vector<ReferencePose>> lanes = {
    {{0.25, 0.25, 0.0}, {0.75, 0.75, 0.0}},
    {{0.25, 0.25, 0.0}, {0.60, 0.0, 0.0}, {0.75, 0.25, 0.0}},
    {{0.10, 0.0, 0.0}, {0.20, 0.10, 0.0}},
    {{0.75, -0.25, 0.0}, {1.0, -0.30, 0.0}},
    {{0.35, 0.021, 0.0}, {0.50, 0.047, 0.0}, {0.70, 0.093, 0.0}, {1.0, 0.2, 0.0}},
    {{0.35, -0.30, 0.0}, {1.0, -0.9, 0.0}},
    {{0.35, 0.8, 0.0}, {1.0, 3.0, 0.0}},
    {{0.60, 0.0, 0.0}},
  };
  for (const double lookahead : {0.60, 0.35}) {
    auto tracker = load_tracker(PURE_PURSUIT, {"x", 0.232, lookahead, 0.50, 0.35});
    auto direct_limits = limits;
    direct_limits.lookahead_m = lookahead;
    for (const auto & lane : lanes) {
      const auto direct = lane_steering(
        lane, direct_limits, [](const ReferencePose & p) -> const ReferencePose & {return p;});
      const auto result = tracker->track(path(lane), 0.16, state());
      ASSERT_EQ(direct.has_value(), result.steering.has_value());
      if (direct) {
        EXPECT_EQ(*direct, result.steering->steering_rad);
      }
    }
  }
}

TEST(PurePursuitTracker, UnusableTargetCannotBeTracked)
{
  auto tracker = load_tracker(PURE_PURSUIT, config);
  const auto result = tracker->track(
    path({{std::numeric_limits<double>::quiet_NaN(), 0.0, 0.0}}), 0.16, state());
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
}

TEST(PurePursuitTracker, RejectsInvalidConfiguration)
{
  auto bad = config;
  bad.lookahead_m = 0.0;
  EXPECT_THROW(load_tracker(PURE_PURSUIT, bad), std::invalid_argument);
}

TEST(TrackerLoader, UnknownClassFailsNamingTheClassAndKnownOnes)
{
  try {
    load_tracker("uamc_tracking/NoSuchTracker", config);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("uamc_tracking/NoSuchTracker"), std::string::npos);
    EXPECT_NE(message.find(PURE_PURSUIT), std::string::npos);
  }
}
}  // namespace
}  // namespace uamc
