#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "gtest/gtest.h"
#include "uamc_assessment/assessment.hpp"

namespace uamc_assessment
{
namespace
{
constexpr float PI = 3.14159265358979323846F;
constexpr auto NO_RETURN = std::numeric_limits<float>::infinity();
constexpr auto INVALID_RETURN = std::numeric_limits<float>::quiet_NaN();
constexpr Footprint TEST_FOOTPRINT{0.30, 0.10, 0.125};
constexpr double TEST_HORIZON = 0.85;
constexpr double SHORT_HORIZON = 0.50;

Scan full_scan()
{
  Scan scan;
  scan.angle_min = -PI;
  scan.angle_increment = 2.0F * PI / 959.0F;
  scan.range_min = 0.05F;
  scan.range_max = 12.0F;
  scan.ranges.assign(960, NO_RETURN);
  return scan;
}

std::size_t beam_at(const Scan & scan, float bearing_degrees)
{
  const float bearing = bearing_degrees * PI / 180.0F;
  return static_cast<std::size_t>(std::lround(
    (bearing - scan.angle_min) / scan.angle_increment));
}

ScanTransform practice_transform()
{
  ScanTransform transform;
  transform.origin_x = 0.105;
  return transform;
}

double practice_left_curvature()
{
  // Use the same float steering and wheelbase as the recorded ROS probe.
  return std::tan(static_cast<double>(0.30F)) / 0.232;
}

TEST(ReverseAssessment, SweepsTheRearArcUsingTheRearOfTheFootprint)
{
  // A return 0.40 m behind the rear axle (0.30 m behind the rear edge) is in the way of backing
  // and not of going forward; one 0.50 m ahead of the axle is the other way around.
  auto behind = full_scan();
  behind.ranges[beam_at(behind, 180.0F)] = 0.50F;
  auto ahead = full_scan();
  ahead.ranges[beam_at(ahead, 0.0F)] = 0.60F;
  ScanTransform at_axle;  // the scan origin at the rear axle
  EXPECT_EQ(assess(behind, at_axle, TEST_FOOTPRINT, 0.0, TEST_HORIZON).coverage, Coverage::Clear);
  const auto blocked = assess_reverse(behind, at_axle, TEST_FOOTPRINT, 0.0, TEST_HORIZON);
  EXPECT_EQ(blocked.coverage, Coverage::Occupied);
  EXPECT_NEAR(blocked.contact_travel_m, 0.50 - TEST_FOOTPRINT.rear, 0.03);
  EXPECT_EQ(assess_reverse(ahead, at_axle, TEST_FOOTPRINT, 0.0, TEST_HORIZON).coverage,
    Coverage::Clear);
  EXPECT_EQ(assess(ahead, at_axle, TEST_FOOTPRINT, 0.0, TEST_HORIZON).coverage, Coverage::Occupied);
}

TEST(ReverseAssessment, ASteeredBackwardArcSwingsTheCarTheOtherWayAround)
{
  // Backing with the wheels turned left swings the rear toward the car's left, so a return on the
  // left-rear is hit, and one on the right-rear is not. Forward, the left turn is the opposite.
  auto left_rear = full_scan();
  left_rear.ranges[beam_at(left_rear, 150.0F)] = 0.45F;
  auto right_rear = full_scan();
  right_rear.ranges[beam_at(right_rear, -150.0F)] = 0.45F;
  ScanTransform at_axle;
  const double curvature = practice_left_curvature();
  EXPECT_EQ(assess_reverse(left_rear, at_axle, TEST_FOOTPRINT, curvature, TEST_HORIZON).coverage,
    Coverage::Occupied);
  EXPECT_EQ(assess_reverse(right_rear, at_axle, TEST_FOOTPRINT, curvature, TEST_HORIZON).coverage,
    Coverage::Clear);
}

TEST(SweptAssessment, FullClearScanCoversTheStraightHorizon)
{
  const auto result = assess(full_scan(), practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_DOUBLE_EQ(result.horizon_m, TEST_HORIZON);
  EXPECT_EQ(result.contact_travel_m, std::numeric_limits<double>::infinity());
  EXPECT_EQ(result.nearest_separation_m, std::numeric_limits<double>::infinity());
}

TEST(SweptAssessment, AdjacentReturnLeavesStraightPathClear)
{
  auto scan = full_scan();
  // The return is about 0.275 m to the left of the scan origin.
  scan.ranges[beam_at(scan, 30.0F)] = 0.55F;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_EQ(result.nearest_separation_m, std::numeric_limits<double>::infinity());
}

TEST(SweptAssessment, ForwardReturnReportsContactAndInitialClearance)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, 0.0F)] = 0.75F;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  ASSERT_EQ(result.coverage, Coverage::Occupied);
  EXPECT_DOUBLE_EQ(result.horizon_m, TEST_HORIZON);
  EXPECT_NEAR(result.nearest_separation_m, 0.555, 0.0001);
  EXPECT_GT(result.contact_travel_m, SHORT_HORIZON);
  EXPECT_LE(result.contact_travel_m, result.nearest_separation_m + 0.0001);
}

TEST(SweptAssessment, ForwardReturnBeyondShortHorizonLeavesPathClear)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, 0.0F)] = 0.75F;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, SHORT_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_DOUBLE_EQ(result.horizon_m, SHORT_HORIZON);
}

TEST(SweptAssessment, HugeFiniteHorizonCannotEstablishCoverage)
{
  const auto result = assess(full_scan(), practice_transform(), TEST_FOOTPRINT,
    0.0, std::numeric_limits<double>::max());

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Assessment horizon yields an invalid sample count");
}

TEST(SweptAssessment, HorizonAtTheStepLimitCannotEstablishCoverage)
{
  constexpr double step_size_m = 0.01;
  constexpr double horizon = std::numeric_limits<unsigned>::max() * step_size_m;
  const auto result = assess(full_scan(), practice_transform(), TEST_FOOTPRINT, 0.0, horizon);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Assessment horizon yields an invalid sample count");
}

TEST(SweptAssessment, FullClearScanCoversTheLeftTurn)
{
  const auto result = assess(full_scan(), practice_transform(), TEST_FOOTPRINT,
    practice_left_curvature(), TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
}

TEST(SweptAssessment, MissingRearFlankRayLeavesTheStraightPathClear)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -120.0F)] = INVALID_RETURN;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
}

TEST(SweptAssessment, LeftTurnNeedsTheRearFlankRay)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -120.0F)] = INVALID_RETURN;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    practice_left_curvature(), TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Invalid beam inside swept footprint");
}

TEST(SweptAssessment, ReturnInTurnInteriorOccludesTheFarSideOfTheSweep)
{
  auto scan = full_scan();
  // The ray sees into the circle's interior, then reaches the far side of the sweep.
  scan.ranges[beam_at(scan, 90.0F)] = 0.50F;

  auto transform = practice_transform();
  transform.origin_x = 0.05;

  const auto result = assess(scan, transform, TEST_FOOTPRINT, 2.0, 1.60);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Occluded swept footprint");
}

TEST(SweptAssessment, PartialAzimuthCannotEstablishCoverage)
{
  auto scan = full_scan();
  scan.ranges.resize(700);

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Assessment requires a full azimuth scan with valid range and angular geometry");
}

TEST(SweptAssessment, FiniteSensorRangeMustReachTheSweptFootprint)
{
  auto scan = full_scan();
  scan.range_max = 0.40F;

  const auto result = assess(scan, practice_transform(), TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Swept footprint extends outside scan ranges");
}

TEST(SweptAssessment, CommissioningReportsThePhysicalBoxDespiteUnknownCoverage)
{
  Scan scan{-PI, PI / 360.0F, 0.15F, 16.0F, std::vector<float>(720, INVALID_RETURN)};
  // The scanner is turned 180 degrees and is 7.1 cm behind the bumper.
  // A return at 47.4 cm from the scanner puts the box 40.3 cm ahead of the bumper.
  ScanTransform transform{0.210, 0.0, {{{-1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}}}};
  constexpr Footprint footprint{0.281, 0.049, 0.1025};
  scan.ranges.front() = 0.474F;

  const auto strict = assess(scan, transform, footprint, 0.0, TEST_HORIZON);
  EXPECT_EQ(strict.coverage, Coverage::Unknown);
  EXPECT_DOUBLE_EQ(strict.horizon_m, 0.0);
  const auto commissioning = assess(
    scan, transform, footprint, 0.0, TEST_HORIZON, SweepCoverage::PrioritizeDetectedObstacles);
  ASSERT_EQ(commissioning.coverage, Coverage::Occupied);
  EXPECT_DOUBLE_EQ(commissioning.horizon_m, TEST_HORIZON);
  EXPECT_NEAR(commissioning.nearest_separation_m, 0.403, 0.001);
  EXPECT_NEAR(commissioning.contact_travel_m, 0.403, 0.015);
}

TEST(SweptAssessment, CommissioningDistinguishesPartialCoverageFromNoDataInTheSweep)
{
  auto scan = full_scan();
  std::fill(scan.ranges.begin(), scan.ranges.end(), INVALID_RETURN);
  // A return well behind the vehicle does not establish forward coverage.
  scan.ranges[beam_at(scan, 180.0F)] = 1.50F;
  const auto evaluate = [&scan] {
      return assess(scan, practice_transform(), TEST_FOOTPRINT, 0.0, TEST_HORIZON,
        SweepCoverage::PrioritizeDetectedObstacles);
    };
  const auto blind = evaluate();
  EXPECT_EQ(blind.coverage, Coverage::Unknown);
  EXPECT_DOUBLE_EQ(blind.horizon_m, 0.0);

  scan.ranges[beam_at(scan, 0.0F)] = 1.50F;
  const auto partial = evaluate();
  EXPECT_EQ(partial.coverage, Coverage::Unknown);
  EXPECT_DOUBLE_EQ(partial.horizon_m, TEST_HORIZON);
  EXPECT_EQ(partial.reason, "Invalid beam inside swept footprint");

  scan.ranges.resize(700);
  const auto malformed = evaluate();
  EXPECT_EQ(malformed.coverage, Coverage::Unknown);
  EXPECT_DOUBLE_EQ(malformed.horizon_m, 0.0);
}

TEST(SweptAssessment, VerticalScanPlaneCannotEstablishCoverage)
{
  auto transform = practice_transform();
  transform.rotation = {{{1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}}};

  const auto result = assess(full_scan(), transform, TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Scan plane is not horizontal");
}

TEST(SweptAssessment, ScannerOriginMustLieInsideTheFootprint)
{
  auto transform = practice_transform();
  transform.origin_y = 0.20;

  const auto result = assess(full_scan(), transform, TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Scan origin must lie inside the practice footprint");
}

TEST(SweptAssessment, NonOrthonormalRotationCannotEstablishCoverage)
{
  auto transform = practice_transform();
  transform.rotation[0][0] = 2.0;

  const auto result = assess(full_scan(), transform, TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Invalid horizontal scan transform");
}

TEST(SweptAssessment, LeftHandedRotationCannotEstablishCoverage)
{
  auto transform = practice_transform();
  transform.rotation = {{{1.0, 0.0, 0.0}, {0.0, -1.0, 0.0}, {0.0, 0.0, 1.0}}};

  const auto result = assess(full_scan(), transform, TEST_FOOTPRINT,
    0.0, TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Invalid horizontal scan transform");
}

TEST(SweptAssessment, NonFiniteCurvatureCannotEstablishCoverage)
{
  const auto reason =
    "Assessment requires a valid footprint and finite curvature and horizon";
  const auto nan_curvature = assess(full_scan(), practice_transform(), TEST_FOOTPRINT,
    std::numeric_limits<double>::quiet_NaN(), TEST_HORIZON);
  EXPECT_EQ(nan_curvature.coverage, Coverage::Unknown);
  EXPECT_EQ(nan_curvature.reason, reason);

  const auto infinite_curvature = assess(full_scan(), practice_transform(), TEST_FOOTPRINT,
    std::numeric_limits<double>::infinity(), TEST_HORIZON);
  EXPECT_EQ(infinite_curvature.coverage, Coverage::Unknown);
  EXPECT_EQ(infinite_curvature.reason, reason);
}

TEST(SweptAssessment, InvalidFootprintCannotEstablishCoverage)
{
  const auto reason =
    "Assessment requires a valid footprint and finite curvature and horizon";
  const Footprint non_positive{0.0, 0.10, 0.125};
  const auto zero_extent = assess(full_scan(), practice_transform(), non_positive,
    0.0, TEST_HORIZON);
  EXPECT_EQ(zero_extent.coverage, Coverage::Unknown);
  EXPECT_EQ(zero_extent.reason, reason);

  const Footprint non_finite{std::numeric_limits<double>::quiet_NaN(), 0.10, 0.125};
  const auto nan_extent = assess(full_scan(), practice_transform(), non_finite,
    0.0, TEST_HORIZON);
  EXPECT_EQ(nan_extent.coverage, Coverage::Unknown);
  EXPECT_EQ(nan_extent.reason, reason);

  const Footprint infinite_extent{std::numeric_limits<double>::infinity(), 0.10, 0.125};
  const auto inf_extent = assess(full_scan(), practice_transform(), infinite_extent,
    0.0, TEST_HORIZON);
  EXPECT_EQ(inf_extent.coverage, Coverage::Unknown);
  EXPECT_EQ(inf_extent.reason, reason);
}

TEST(SweptAssessment, YawRotationAndCurvatureStillCoverTheHorizon)
{
  constexpr double yaw = 0.35;
  const auto scan = full_scan();
  auto transform = practice_transform();
  transform.rotation = {{{std::cos(yaw), -std::sin(yaw), 0.0},
    {std::sin(yaw), std::cos(yaw), 0.0}, {0.0, 0.0, 1.0}}};

  const auto result = assess(scan, transform, TEST_FOOTPRINT,
    practice_left_curvature(), TEST_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_DOUBLE_EQ(result.horizon_m, TEST_HORIZON);
}

TEST(SweptAssessment, UsesScanYawToLocateForwardReturn)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -90.0F)] = 0.75F;
  auto transform = practice_transform();
  transform.rotation = {{{0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}};

  const auto result = assess(scan, transform, TEST_FOOTPRINT, 0.0, TEST_HORIZON);

  ASSERT_EQ(result.coverage, Coverage::Occupied);
  EXPECT_NEAR(result.nearest_separation_m, 0.555, 0.0001);
}
// The labeled rehearsal candidate leaves its lane and returns to the same heading.
std::vector<PathSample> out_and_back()
{
  std::vector<PathSample> path;
  double progress = 0.0;
  for (int step = 0; step <= 510; ++step) {
    const double x = step * 0.005;
    const bool outbound = x <= 0.83;
    const double length = outbound ? 0.83 : 1.03;
    const double t = outbound ? x / length : std::max(0.0, (x - 1.52) / length);
    const double offset = 0.10 * t * t * t * (10.0 + t * (-15.0 + 6.0 * t));
    const double slope = 3.0 * t * t * (1.0 - t) * (1.0 - t) / length;
    const double y = outbound ? offset : 0.10 - offset;
    const double yaw = std::atan(outbound ? slope : -slope);
    if (!path.empty()) {
      progress += std::hypot(x - path.back().x_m, y - path.back().y_m);
    }
    path.push_back({progress, x, y, yaw});
  }
  return path;
}

// Ray-cast the simulator's 0.27 x 0.18 m obstacle at the practice scan plane.
Scan scan_with_box(double center_x, double center_y, double half_length = 0.135,
  double half_width = 0.09)
{
  auto scan = full_scan();
  const auto transform = practice_transform();
  for (std::size_t i = 0; i < scan.ranges.size(); ++i) {
    const double angle = scan.angle_min + i * static_cast<double>(scan.angle_increment);
    const double c = std::cos(angle);
    const double s = std::sin(angle);
    if (std::abs(c) < 1e-6 || std::abs(s) < 1e-6) {
      continue;
    }
    const double tx1 = (center_x - half_length - transform.origin_x) / c;
    const double tx2 = (center_x + half_length - transform.origin_x) / c;
    const double ty1 = (center_y - half_width) / s;
    const double ty2 = (center_y + half_width) / s;
    const double near = std::max(std::min(tx1, tx2), std::min(ty1, ty2));
    if (near >= scan.range_min && near <= std::min(std::max(tx1, tx2), std::max(ty1, ty2))) {
      scan.ranges[i] = static_cast<float>(near);
    }
  }
  return scan;
}

TEST(SampledPathCoverage, NearClearanceDoesNotProveTheReturnIsObserved)
{
  const auto path = out_and_back();
  const auto transform = practice_transform();
  const auto visible = scan_with_box(1.10, -0.195);
  const auto shadowed = scan_with_box(1.10, -0.148);

  EXPECT_EQ(assess(shadowed, transform, TEST_FOOTPRINT, 0.0, 0.50).coverage, Coverage::Clear);
  const auto clear = assess_path(visible, transform, TEST_FOOTPRINT, path);
  EXPECT_EQ(clear.coverage, Coverage::Clear) << clear.reason;
  const auto unknown = assess_path(shadowed, transform, TEST_FOOTPRINT, path);
  EXPECT_EQ(unknown.coverage, Coverage::Unknown);
  EXPECT_EQ(unknown.reason, "Observed return occludes requested geometry");
}
TEST(ConflictRegionCoverage, OccupiedOrHiddenCrossingRequiresObservedClearance)
{
  constexpr ConflictRegion crossing{1.25, 0.0, 0.0, 0.23, 0.18};
  const auto transform = practice_transform();
  const auto occupied = assess_conflict_region(scan_with_box(1.21, 0.02), transform, crossing);
  EXPECT_EQ(occupied.coverage, Coverage::Occupied);

  const auto hidden = assess_conflict_region(scan_with_box(0.70, 0.0), transform, crossing);
  EXPECT_EQ(hidden.coverage, Coverage::Unknown);
  EXPECT_EQ(hidden.reason, "Observed return occludes requested geometry");

  auto scan = full_scan();
  const auto clear = assess_conflict_region(scan, transform, crossing);
  EXPECT_EQ(clear.coverage, Coverage::Clear) << clear.reason;
  scan.ranges[beam_at(scan, 2.0F)] = INVALID_RETURN;
  const auto dropout = assess_conflict_region(scan, transform, crossing);
  EXPECT_EQ(dropout.coverage, Coverage::Unknown);
  EXPECT_EQ(dropout.reason, "Invalid beam intersects requested geometry");
}
TEST(SampledPathCoverage, AReturnInThePathDeniesCoverage)
{
  const auto centered = scan_with_box(1.10, 0.0);
  const auto result = assess_path(centered, practice_transform(), TEST_FOOTPRINT, out_and_back());
  EXPECT_EQ(result.coverage, Coverage::Occupied);
}

TEST(SampledPathCoverage, IncludesContactBetweenSuppliedPoses)
{
  const std::vector<PathSample> path{{0.0, 0.0, 0.0, 0.0}, {0.008, 0.008, 0.0, 0.10}};
  // The front-right corner at half progress clears the end faces of both
  // endpoint footprints. Aim one beam just inside that intermediate corner.
  const double target_x = 0.004 + 0.2998 * std::cos(0.05) + 0.1248 * std::sin(0.05);
  const double target_y = 0.2998 * std::sin(0.05) - 0.1248 * std::cos(0.05);
  ASSERT_GT(target_x, 0.30);
  ASSERT_LT(-(target_x - 0.008) * std::sin(0.10) + target_y * std::cos(0.10), -0.125);

  auto scan = full_scan();
  const std::size_t i = beam_at(scan, 0.0F);
  auto transform = practice_transform();
  const double yaw = std::atan2(target_y, target_x - transform.origin_x) -
    (scan.angle_min + i * static_cast<double>(scan.angle_increment));
  transform.rotation = {{{std::cos(yaw), -std::sin(yaw), 0.0},
    {std::sin(yaw), std::cos(yaw), 0.0}, {0.0, 0.0, 1.0}}};
  scan.ranges[i] = static_cast<float>(std::hypot(target_x - transform.origin_x, target_y));

  const auto result = assess_path(scan, transform, TEST_FOOTPRINT, path);
  EXPECT_EQ(result.coverage, Coverage::Occupied);
}

TEST(SampledPathCoverage, RejectsMalformedOrGappedGeometry)
{
  const auto scan = full_scan();
  const auto transform = practice_transform();
  const auto status = [&](const std::vector<PathSample> & path) {
      return assess_path(scan, transform, TEST_FOOTPRINT, path).coverage;
    };
  EXPECT_EQ(status({}), Coverage::Unknown);
  EXPECT_EQ(status({{0.0, 0.0, 0.0, 0.0}, {0.02, 0.02, 0.0, 0.0}}), Coverage::Unknown);
  EXPECT_EQ(status({{0.0, 0.0, 0.0, 0.0}, {0.01, 0.02, 0.0, 0.0}}), Coverage::Unknown);
  EXPECT_EQ(status({{0.0, 0.0, 0.0, 0.0}, {0.00, 0.01, 0.0, 0.0}}), Coverage::Unknown);
  EXPECT_EQ(status({{0.0, 0.0, 0.0, 0.0}, {0.01, 0.01, 0.0, 0.12}}), Coverage::Unknown);

  auto path = out_and_back();
  path.back().yaw_rad = std::numeric_limits<double>::quiet_NaN();
  EXPECT_EQ(status(path), Coverage::Unknown);
  path = out_and_back();
  for (int step = 1; step <= 120; ++step) {
    const auto last = path.back();
    path.push_back({last.progress_m + 0.005, last.x_m + 0.005, last.y_m, last.yaw_rad});
  }
  EXPECT_EQ(status(path), Coverage::Unknown);
}

TEST(SampledPathCoverage, CannotClaimBeyondRemainingScanRange)
{
  auto scan = full_scan();
  scan.range_max = 2.0F;
  const auto result = assess_path(scan, practice_transform(), TEST_FOOTPRINT, out_and_back());
  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Requested geometry extends outside scan ranges");
}

TEST(SampledPathCoverage, UsesTheAcquisitionTransformInThePathFrame)
{
  auto path = out_and_back();
  constexpr double heading = 3.10;
  const double c = std::cos(heading);
  const double s = std::sin(heading);
  for (auto & sample : path) {
    const double x = sample.x_m;
    sample.x_m = 2.0 + c * x - s * sample.y_m;
    sample.y_m = 0.4 + s * x + c * sample.y_m;
    sample.yaw_rad = std::remainder(sample.yaw_rad + heading, 6.283185307179586);
  }
  ScanTransform transform;
  transform.origin_x = 2.0 + 0.105 * c;
  transform.origin_y = 0.4 + 0.105 * s;
  transform.rotation = {{{c, -s, 0.0}, {s, c, 0.0}, {0.0, 0.0, 1.0}}};

  auto scan = scan_with_box(1.10, -0.195);
  const auto clear = assess_path(scan, transform, TEST_FOOTPRINT, path);
  ASSERT_EQ(clear.coverage, Coverage::Clear) << clear.reason;
  scan.ranges[beam_at(scan, 0.0F)] = INVALID_RETURN;
  const auto dropout = assess_path(scan, transform, TEST_FOOTPRINT, path);
  EXPECT_EQ(dropout.coverage, Coverage::Unknown);
  EXPECT_EQ(dropout.reason, "Invalid beam intersects requested geometry");
}

TEST(ConflictRegionCoverage, ChecksBetweenRaysAtTheAzimuthSeam)
{
  auto scan = full_scan();
  const auto transform = practice_transform();
  const double bearing = scan.angle_min + 0.48 * scan.angle_increment;
  // This thin closed region falls between two rays near the rear of the scan.
  const ConflictRegion patch{
    transform.origin_x + std::cos(bearing), std::sin(bearing), bearing, 0.025, 0.0005};
  ASSERT_EQ(assess_conflict_region(scan, transform, patch).coverage, Coverage::Clear);

  scan.ranges.front() = INVALID_RETURN;
  const auto result = assess_conflict_region(scan, transform, patch);
  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Invalid beam intersects requested geometry");
}

TEST(ConflictRegionCoverage, IncludesTheClosedBoundary)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, 0.0F)] = 1.0F;
  const auto transform = practice_transform();
  const auto beam = beam_at(scan, 0.0F);
  const double bearing = scan.angle_min + beam * static_cast<double>(scan.angle_increment);
  const ConflictRegion crossing{
    transform.origin_x + 1.25 * std::cos(bearing), 1.25 * std::sin(bearing), bearing, 0.25, 0.18};
  EXPECT_EQ(assess_conflict_region(scan, transform, crossing).coverage, Coverage::Occupied);
}

TEST(ConflictRegionCoverage, RejectsDataLossAndInvalidGeometry)
{
  auto scan = full_scan();
  auto transform = practice_transform();
  constexpr ConflictRegion crossing{0.85, -0.45, 0.4, 0.25, 0.18};
  ASSERT_EQ(assess_conflict_region(scan, transform, crossing).coverage, Coverage::Clear);
  transform.rotation[0][0] = -1.0;
  EXPECT_EQ(assess_conflict_region(scan, transform, crossing).coverage, Coverage::Unknown);
  transform = practice_transform();

  auto malformed = crossing;
  malformed.half_length_m = 0.0;
  EXPECT_EQ(assess_conflict_region(scan, transform, malformed).coverage, Coverage::Unknown);
  EXPECT_EQ(assess_conflict_region(scan, transform, {0.14, 0.0, 0.0, 0.02, 0.01}).coverage,
    Coverage::Unknown);
  scan.ranges.clear();
  EXPECT_EQ(assess_conflict_region(scan, transform, crossing).coverage, Coverage::Unknown);
}
}  // namespace
}  // namespace uamc_assessment
