#include <cmath>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_tracking/lane_steering.hpp"
#include "uamc_tracking/testing/tracker_contract.hpp"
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

TrackerState state()
{
  TrackerState result;
  result.stamp_ns = NOW_NS;
  return result;
}

// Implementations under the contract. A later tracker adds its own case (the
// Nav2 host does in uamc_tracking_nav2).
using contract::TrackerContract;
INSTANTIATE_TEST_SUITE_P(Trackers, TrackerContract,
  ::testing::Values(contract::TrackerCase{"PurePursuit",
    [](const TrackerConfig & c) {return load_tracker(PURE_PURSUIT, c);}}));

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
