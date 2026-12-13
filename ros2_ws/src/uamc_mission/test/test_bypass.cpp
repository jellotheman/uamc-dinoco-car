#include <algorithm>
#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "uamc_mission/bypass.hpp"
#include "uamc_mission/bypass_departure.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;
using uamc_assessment::Footprint;
using uamc_assessment::Scan;
using uamc_assessment::ScanTransform;

constexpr double PI = 3.14159265358979323846;
constexpr double LASER_X_M = 0.105;
constexpr Footprint CAR{0.300, 0.100, 0.125};

Scan post_scan(double center_y)
{
  Scan scan{
    static_cast<float>(-PI), static_cast<float>(2.0 * PI / 959), 0.05f, 12.0f,
    std::vector<float>(960, std::numeric_limits<float>::infinity())
  };
  for (std::size_t beam = 0; beam < scan.ranges.size(); ++beam) {
    const double bearing = scan.angle_min + beam * static_cast<double>(scan.angle_increment);
    const double cos_bearing = std::cos(bearing);
    const double sin_bearing = std::sin(bearing);
    if (cos_bearing <= 0.0 || sin_bearing >= 0.0) {
      continue;
    }
    const double near = std::max(
      (0.785 - LASER_X_M) / cos_bearing, (center_y + 0.007) / sin_bearing);
    const double far = std::min(
      (0.815 - LASER_X_M) / cos_bearing, (center_y - 0.007) / sin_bearing);
    if (near <= far) {
      scan.ranges[beam] = static_cast<float>(near);
    }
  }
  return scan;
}

TEST(BypassReference, SamplesTheDeclaredOutboundPlateauAndReturnWithinArcBounds)
{
  const auto reference = BypassReference::make({0.0, 0.0}, 1.0);
  ASSERT_TRUE(reference);
  const auto & path = reference->path();
  ASSERT_GT(path.size(), 255U);
  EXPECT_DOUBLE_EQ(path.front().progress_m, 0.0);
  EXPECT_DOUBLE_EQ(path.front().x_m, 0.0);
  EXPECT_DOUBLE_EQ(path.front().y_m, 0.0);
  EXPECT_DOUBLE_EQ(path.front().yaw_rad, 0.0);
  EXPECT_NEAR(path.back().progress_m, 2.56633, 0.001);
  EXPECT_DOUBLE_EQ(path.back().x_m, 2.55);
  EXPECT_DOUBLE_EQ(path.back().y_m, 0.0);
  EXPECT_DOUBLE_EQ(path.back().yaw_rad, 0.0);

  for (std::size_t i = 1; i < path.size(); ++i) {
    const auto & previous = path[i - 1];
    const auto & current = path[i];
    const double arc = current.progress_m - previous.progress_m;
    EXPECT_LE(arc, 0.01);
    EXPECT_GE(arc + 1e-9, std::hypot(current.x_m - previous.x_m, current.y_m - previous.y_m));
    EXPECT_LE(std::abs(current.yaw_rad - previous.yaw_rad) / arc, 1.0);
    if (current.x_m >= 0.83 && current.x_m <= 1.52) {
      EXPECT_NEAR(current.y_m, 0.10, 1e-12);
      EXPECT_NEAR(current.yaw_rad, 0.0, 1e-12);
    }
  }
}

TEST(BypassReference, DepartureScanDistinguishesNominalFromOccludedReturn)
{
  const auto reference = BypassReference::make({0.0, 0.0}, 2.35);
  ASSERT_TRUE(reference);
  const ScanTransform transform{LASER_X_M, 0.0};
  const auto nominal = post_scan(-0.112);
  EXPECT_EQ(uamc_assessment::assess(nominal, transform, CAR, 0.0, 0.85).coverage, Coverage::Occupied);
  const auto clear = uamc_assessment::assess_path(nominal, transform, CAR, reference->path());
  EXPECT_EQ(clear.coverage, Coverage::Clear) << clear.reason;
  const auto blocked = uamc_assessment::assess_path(
    post_scan(-0.046), transform, CAR, reference->path());
  EXPECT_NE(blocked.coverage, Coverage::Clear) << blocked.reason;
}

TEST(BypassReference, TracksRelativeToTheNewLaneFrameAndDeniesInfeasibleDeparture)
{
  EXPECT_FALSE(BypassReference::make({0.0, 0.0}, 0.5));
  EXPECT_FALSE(BypassReference::make({0.15, 0.0}, 2.35));
  EXPECT_FALSE(BypassReference::make(
    {0.0, 0.0}, 2.35, BypassGeometry{0.10, 2.55, 0.83, 0.80}));

  const auto reference = BypassReference::make({-0.02, 0.04}, 2.35);
  ASSERT_TRUE(reference);
  EXPECT_DOUBLE_EQ(reference->path().front().x_m, 0.0);
  EXPECT_DOUBLE_EQ(reference->path().front().y_m, 0.0);
  EXPECT_DOUBLE_EQ(reference->path().front().yaw_rad, 0.0);
  const auto & end = reference->path().back();
  EXPECT_NEAR(end.y_m, -0.02 + end.x_m * std::tan(0.04), 1e-12);
  EXPECT_NEAR(end.yaw_rad, 0.04, 1e-12);

  const auto points = reference->tracking_points(end.progress_m, {-0.02, 0.0});
  ASSERT_GE(points.size(), 2U);
  EXPECT_NEAR(points.front().x, 0.0, 1e-12);
  EXPECT_NEAR(points.front().y, -0.02, 1e-12);
  EXPECT_NEAR(points.back().y, -0.02, 1e-12);
  EXPECT_GT(points.back().x, 0.6);
}

TEST(BypassReference, CheckedPathTrackingIsExpressedAtTheProgressPose)
{
  const auto reference = BypassReference::make({0.0, 0.0}, 1.0);
  ASSERT_TRUE(reference);
  const auto & path = reference->path();
  const auto pose = std::find_if(path.begin(), path.end(),
    [](const auto & point) {return point.x_m >= 0.50;});
  ASSERT_NE(pose, path.end());
  ASSERT_GT(std::abs(pose->yaw_rad), 0.05);
  const auto alignment = reference->expected_alignment(pose->progress_m);
  ASSERT_TRUE(alignment);
  const auto points = reference->tracking_points(pose->progress_m, *alignment);
  ASSERT_FALSE(points.empty());
  EXPECT_NEAR(points.front().x, 0.0, 1e-9);
  EXPECT_NEAR(points.front().y, 0.0, 1e-9);
}

TEST(BypassReference, LivePoseTransformsTheSameCheckedLaneFramePoints)
{
  const auto reference = BypassReference::make({0.0, 0.0}, 1.0);
  ASSERT_TRUE(reference);
  const double progress = 0.50;
  const LaneAlignment a{-0.03, -0.12};
  const LaneAlignment b{-0.05, -0.18};
  const auto first = reference->tracking_points(progress, a);
  const auto second = reference->tracking_points(progress, b);
  ASSERT_EQ(first.size(), second.size());
  ASSERT_GT(first.size(), 5U);
  for (std::size_t i = 0; i < first.size(); ++i) {
    const auto lane_y = [](BypassTrackingPoint p, LaneAlignment lane) {
      return -p.x * std::sin(lane.yaw_rad) + p.y * std::cos(lane.yaw_rad) -
             lane.center_y_m * std::cos(lane.yaw_rad);
    };
    const auto lane_x = [](BypassTrackingPoint p, LaneAlignment lane) {
      return p.x * std::cos(lane.yaw_rad) + p.y * std::sin(lane.yaw_rad);
    };
    EXPECT_NEAR(lane_x(first[i], a), lane_x(second[i], b), 1e-12);
    EXPECT_NEAR(lane_y(first[i], a), lane_y(second[i], b), 1e-12);
  }
}

TEST(BypassReference, ExpectedAlignmentFollowsTheCheckedPathAndItsDeparturePose)
{
  const LaneAlignment checked{-0.02, 0.04};
  const auto reference = BypassReference::make(checked, 2.35);
  ASSERT_TRUE(reference);

  // At the departure pose the checked path reproduces its own build alignment.
  const auto departed = reference->expected_alignment(0.0);
  ASSERT_TRUE(departed);
  EXPECT_NEAR(departed->center_y_m, checked.center_y_m, 1e-12);
  EXPECT_NEAR(departed->yaw_rad, checked.yaw_rad, 1e-12);

  // Tracking the reference at the plateau offset observes the lane shifted
  // by the offset, and clamped progress observes the path's end alignment.
  const auto nominal = BypassReference::make({0.0, 0.0}, 1.0);
  ASSERT_TRUE(nominal);
  const auto plateau = nominal->expected_alignment(1.0);
  ASSERT_TRUE(plateau);
  EXPECT_NEAR(plateau->center_y_m, -0.10, 0.005);
  EXPECT_NEAR(plateau->yaw_rad, 0.0, 0.01);
  const auto beyond = nominal->expected_alignment(1e4);
  ASSERT_TRUE(beyond);
  EXPECT_NEAR(beyond->center_y_m, 0.0, 1e-12);
  EXPECT_NEAR(beyond->yaw_rad, 0.0, 1e-12);
  EXPECT_FALSE(nominal->expected_alignment(-0.1));
  EXPECT_FALSE(nominal->expected_alignment(std::numeric_limits<double>::quiet_NaN()));
}

TEST(BypassReference, RealignedCandidateRechecksItsOwnPathAgainstTheSameScan)
{
  // The review's reproduced scenario at standstill: the checked candidate
  // stays Clear while the lane alignment shifts, and the realigned path
  // against the same obstacle scan does not clear, so the departure holds.
  const auto checked = BypassReference::make({0.0, 0.0}, 2.35);
  ASSERT_TRUE(checked);
  const ScanTransform transform{LASER_X_M, 0.0};
  const auto clearance = post_scan(-0.060);
  EXPECT_EQ(uamc_assessment::assess_path(clearance, transform, CAR, checked->path()).coverage,
    Coverage::Clear);
  const auto realigned = BypassReference::make({-0.02, 0.0}, 2.35);
  ASSERT_TRUE(realigned);
  const auto blocked = uamc_assessment::assess_path(clearance, transform, CAR, realigned->path());
  EXPECT_NE(blocked.coverage, Coverage::Clear) << blocked.reason;
}
}  // namespace
TEST(BypassReference, ARightPassIsTheLeftPassMirroredAboutTheLane)
{
  BypassGeometry right;
  right.side = BypassSide::Right;
  const auto left_ref = BypassReference::make({0.0, 0.0}, 1.0);
  const auto right_ref = BypassReference::make({0.0, 0.0}, 1.0, right);
  ASSERT_TRUE(left_ref);
  ASSERT_TRUE(right_ref);
  const auto & left_path = left_ref->path();
  const auto & right_path = right_ref->path();
  ASSERT_EQ(left_path.size(), right_path.size());
  double widest = 0.0;
  for (std::size_t i = 0; i < left_path.size(); ++i) {
    EXPECT_NEAR(right_path[i].x_m, left_path[i].x_m, 1e-12);
    EXPECT_NEAR(right_path[i].y_m, -left_path[i].y_m, 1e-12);
    EXPECT_NEAR(right_path[i].yaw_rad, -left_path[i].yaw_rad, 1e-12);
    EXPECT_NEAR(right_path[i].progress_m, left_path[i].progress_m, 1e-12);
    widest = std::min(widest, right_path[i].y_m);
  }
  EXPECT_NEAR(widest, -0.10, 1e-9);  // the offset, to the right
}

TEST(BypassReference, AMirroredLaneAlignmentGivesAMirroredRightPass)
{
  BypassGeometry right;
  right.side = BypassSide::Right;
  const auto left_ref = BypassReference::make({0.005, 0.02}, 3.0);
  const auto right_ref = BypassReference::make({-0.005, -0.02}, 3.0, right);
  ASSERT_TRUE(left_ref);
  ASSERT_TRUE(right_ref);
  for (std::size_t i = 0; i < left_ref->path().size(); ++i) {
    EXPECT_NEAR(right_ref->path()[i].y_m, -left_ref->path()[i].y_m, 1e-9);
  }
  const auto expected_left = left_ref->expected_alignment(1.0);
  const auto expected_right = right_ref->expected_alignment(1.0);
  ASSERT_TRUE(expected_left && expected_right);
  EXPECT_NEAR(expected_right->center_y_m, -expected_left->center_y_m, 1e-9);
  EXPECT_NEAR(expected_right->yaw_rad, -expected_left->yaw_rad, 1e-9);
}

// The departure tests the Basic and the route bypass handlers share.
TEST(BypassDeparture, ContactMustBeAheadAndWithinTheHoldDistancePlusMargin)
{
  EXPECT_TRUE(bypass_contact_at_departure(0.5, 0.5));
  EXPECT_TRUE(bypass_contact_at_departure(0.5 + kBypassDepartureMarginM, 0.5));
  EXPECT_FALSE(bypass_contact_at_departure(0.5 + kBypassDepartureMarginM + 1e-6, 0.5));
  EXPECT_FALSE(bypass_contact_at_departure(0.0, 0.5));
  EXPECT_FALSE(bypass_contact_at_departure(std::nullopt, 0.5));
  EXPECT_FALSE(bypass_contact_at_departure(std::numeric_limits<double>::quiet_NaN(), 0.5));
}

TEST(BypassDeparture, ClearOnlyWhenObservedClearSinceTheHoldWithAUsableBypass)
{
  const auto clear = [](Coverage coverage, std::int64_t stamp, std::optional<std::int64_t> hold,
      std::optional<double> length, std::optional<double> steering) {
      return bypass_clear_to_depart(coverage, stamp, hold, length, steering);
    };
  EXPECT_TRUE(clear(Coverage::Clear, 100, 100, 1.0, 0.1));
  EXPECT_FALSE(clear(Coverage::Clear, 99, 100, 1.0, 0.1));
  EXPECT_FALSE(clear(Coverage::Clear, 100, std::nullopt, 1.0, 0.1));
  EXPECT_FALSE(clear(Coverage::Occupied, 100, 100, 1.0, 0.1));
  EXPECT_FALSE(clear(Coverage::Unknown, 100, 100, 1.0, 0.1));
  EXPECT_TRUE(clear(Coverage::Clear, 100, 100, kBypassMaxLengthM, 0.0));
  EXPECT_FALSE(clear(Coverage::Clear, 100, 100, kBypassMaxLengthM + 0.01, 0.0));
  EXPECT_FALSE(clear(Coverage::Clear, 100, 100, 0.0, 0.0));
  EXPECT_FALSE(clear(Coverage::Clear, 100, 100, 1.0, std::nullopt));
}
}  // namespace uamc
