#ifndef UAMC_TRACKING__TESTING__TRACKER_CONTRACT_HPP_
#define UAMC_TRACKING__TESTING__TRACKER_CONTRACT_HPP_

// The tracker contract suite, shared by every implementation's tests. Include
// it in one translation unit per test binary and instantiate it with
// INSTANTIATE_TEST_SUITE_P(Name, TrackerContract, ::testing::Values(TrackerCase{...})).
// The reference is in the body frame; an Odom-frame implementation is tested
// with the state at the origin and odom == base_link.

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
namespace contract
{
constexpr std::int64_t CONTRACT_NOW_NS = 10'000'000'000;

// Limits every implementation is initialized with in the contract.
inline TrackerConfig contract_config() {return TrackerConfig{"lane", 0.232, 0.60, 0.50, 0.35};}

// Builds an initialized tracker that is ready to track.
struct TrackerCase
{
  std::string name;
  std::function<std::shared_ptr<Tracker>(const TrackerConfig &)> make;
};

inline std::ostream & operator<<(std::ostream & out, const TrackerCase & value)
{
  return out << value.name;
}

inline ReferencePath contract_path(std::vector<ReferencePose> poses)
{
  ReferencePath reference;
  reference.stamp_ns = CONTRACT_NOW_NS;
  reference.id = 1;
  reference.poses = std::move(poses);
  return reference;
}

inline ReferencePath contract_line(double slope, double lateral)
{
  std::vector<ReferencePose> poses;
  for (double x = 0.35; x <= 1.0001; x += 0.05) {
    poses.push_back({x, lateral + slope * x, 0.0});
  }
  return contract_path(std::move(poses));
}

inline TrackerState contract_state()
{
  TrackerState result;
  result.stamp_ns = CONTRACT_NOW_NS;
  return result;
}

class TrackerContract : public ::testing::TestWithParam<TrackerCase>
{
protected:
  void SetUp() override {tracker_ = GetParam().make(contract_config());}
  TrackResult track(const ReferencePath & reference, TrackerState s = contract_state())
  {
    return tracker_->track(reference, 0.16, s);
  }
  std::shared_ptr<Tracker> tracker_;
};

TEST_P(TrackerContract, StraightPathGivesZeroSteering)
{
  const auto result = track(contract_line(0.0, 0.0));
  ASSERT_TRUE(result.steering);
  EXPECT_EQ(result.steering->steering_rad, 0.0);
  EXPECT_EQ(result.steering->curvature, 0.0);
  EXPECT_FALSE(result.steering->saturated);
}

TEST_P(TrackerContract, PathCurvingLeftSteersLeftAndRightSteersRight)
{
  const auto left = track(contract_line(0.2, 0.0));
  const auto right = track(contract_line(-0.2, 0.0));
  ASSERT_TRUE(left.steering && right.steering);
  EXPECT_GT(left.steering->steering_rad, 0.0);
  EXPECT_GT(left.steering->curvature, 0.0);
  EXPECT_LT(right.steering->steering_rad, 0.0);
  EXPECT_LT(right.steering->curvature, 0.0);
}

TEST_P(TrackerContract, LateralOffsetSteersBack)
{
  const auto left_of_car = track(contract_line(0.0, 0.10));
  const auto right_of_car = track(contract_line(0.0, -0.10));
  ASSERT_TRUE(left_of_car.steering && right_of_car.steering);
  EXPECT_GT(left_of_car.steering->steering_rad, 0.0);
  EXPECT_LT(right_of_car.steering->steering_rad, 0.0);
}

TEST_P(TrackerContract, ReverseReferenceCannotBeTracked)
{
  auto reference = contract_line(0.0, 0.0);
  reference.direction = Direction::Reverse;
  const auto result = track(reference);
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::Unsupported);
  EXPECT_FALSE(result.failure->reason.empty());
}

TEST_P(TrackerContract, StaleReferenceCannotBeTracked)
{
  auto stale = contract_state();
  stale.stamp_ns = CONTRACT_NOW_NS + 400'000'000;
  const auto result = track(contract_line(0.0, 0.0), stale);
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::StaleReference);

  auto fresh = contract_state();
  fresh.stamp_ns = CONTRACT_NOW_NS + 350'000'000;
  EXPECT_TRUE(track(contract_line(0.0, 0.0), fresh).steering);
}

TEST_P(TrackerContract, EmptyReferenceCannotBeTracked)
{
  const auto result = track(contract_path({}));
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::NoReference);
}

TEST_P(TrackerContract, SteeringNeverExceedsTheClamp)
{
  // A reference ending 0.25 m ahead and 0.25 m aside needs more than the clamp.
  const auto left = track(contract_path({{0.15, 0.0, 0.0}, {0.25, 0.25, 0.0}}));
  const auto right = track(contract_path({{0.15, 0.0, 0.0}, {0.25, -0.25, 0.0}}));
  ASSERT_TRUE(left.steering && right.steering);
  EXPECT_EQ(left.steering->steering_rad, contract_config().max_steering_rad);
  EXPECT_TRUE(left.steering->saturated);
  EXPECT_EQ(right.steering->steering_rad, -contract_config().max_steering_rad);
  EXPECT_TRUE(right.steering->saturated);
}
}  // namespace contract
}  // namespace uamc

#endif  // UAMC_TRACKING__TESTING__TRACKER_CONTRACT_HPP_
