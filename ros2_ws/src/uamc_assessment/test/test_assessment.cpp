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
constexpr Footprint PRACTICE_FOOTPRINT{0.30, 0.10, 0.125};
constexpr double PRACTICE_HORIZON = 0.85;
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

TEST(SweptAssessment, FullClearScanCoversTheStraightHorizon)
{
  const auto result = assess(full_scan(), practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_DOUBLE_EQ(result.horizon_m, PRACTICE_HORIZON);
  EXPECT_EQ(result.contact_travel_m, std::numeric_limits<double>::infinity());
  EXPECT_EQ(result.nearest_separation_m, std::numeric_limits<double>::infinity());
}

TEST(SweptAssessment, AdjacentReturnLeavesStraightPathClear)
{
  auto scan = full_scan();
  // The return is about 0.275 m to the left of the scan origin.
  scan.ranges[beam_at(scan, 30.0F)] = 0.55F;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_EQ(result.nearest_separation_m, std::numeric_limits<double>::infinity());
}

TEST(SweptAssessment, ForwardReturnReportsContactAndInitialClearance)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, 0.0F)] = 0.75F;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  ASSERT_EQ(result.coverage, Coverage::Occupied);
  EXPECT_DOUBLE_EQ(result.horizon_m, PRACTICE_HORIZON);
  EXPECT_NEAR(result.nearest_separation_m, 0.555, 0.0001);
  EXPECT_GT(result.contact_travel_m, SHORT_HORIZON);
  EXPECT_LE(result.contact_travel_m, result.nearest_separation_m + 0.0001);
}

TEST(SweptAssessment, ForwardReturnBeyondShortHorizonLeavesPathClear)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, 0.0F)] = 0.75F;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, SHORT_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
  EXPECT_DOUBLE_EQ(result.horizon_m, SHORT_HORIZON);
}

TEST(SweptAssessment, HugeFiniteHorizonCannotEstablishCoverage)
{
  const auto result = assess(full_scan(), practice_transform(), PRACTICE_FOOTPRINT,
    0.0, std::numeric_limits<double>::max());

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Assessment horizon yields an invalid sample count");
}

TEST(SweptAssessment, HorizonAtTheStepLimitCannotEstablishCoverage)
{
  constexpr double step_size_m = 0.01;
  constexpr double horizon = std::numeric_limits<unsigned>::max() * step_size_m;
  const auto result = assess(full_scan(), practice_transform(), PRACTICE_FOOTPRINT, 0.0, horizon);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Assessment horizon yields an invalid sample count");
}

TEST(SweptAssessment, FullClearScanCoversTheLeftTurn)
{
  const auto result = assess(full_scan(), practice_transform(), PRACTICE_FOOTPRINT,
    practice_left_curvature(), PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
}

TEST(SweptAssessment, MissingRearFlankRayLeavesTheStraightPathClear)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -120.0F)] = INVALID_RETURN;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Clear);
}

TEST(SweptAssessment, LeftTurnNeedsTheRearFlankRay)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -120.0F)] = INVALID_RETURN;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    practice_left_curvature(), PRACTICE_HORIZON);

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

  const auto result = assess(scan, transform, PRACTICE_FOOTPRINT, 2.0, 1.60);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Occluded swept footprint");
}

TEST(SweptAssessment, PartialAzimuthCannotEstablishCoverage)
{
  auto scan = full_scan();
  scan.ranges.resize(700);

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Practice requires a full azimuth scan with valid range and angular geometry");
}

TEST(SweptAssessment, FiniteSensorRangeMustReachTheSweptFootprint)
{
  auto scan = full_scan();
  scan.range_max = 0.40F;

  const auto result = assess(scan, practice_transform(), PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Swept footprint extends outside scan ranges");
}

TEST(SweptAssessment, VerticalScanPlaneCannotEstablishCoverage)
{
  auto transform = practice_transform();
  transform.rotation = {{{1.0, 0.0, 0.0}, {0.0, 0.0, -1.0}, {0.0, 1.0, 0.0}}};

  const auto result = assess(full_scan(), transform, PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Scan plane is not horizontal");
}

TEST(SweptAssessment, ScannerOriginMustLieInsideTheFootprint)
{
  auto transform = practice_transform();
  transform.origin_y = 0.20;

  const auto result = assess(full_scan(), transform, PRACTICE_FOOTPRINT,
    0.0, PRACTICE_HORIZON);

  EXPECT_EQ(result.coverage, Coverage::Unknown);
  EXPECT_EQ(result.reason, "Scan origin must lie inside the practice footprint");
}

TEST(SweptAssessment, UsesScanYawToLocateForwardReturn)
{
  auto scan = full_scan();
  scan.ranges[beam_at(scan, -90.0F)] = 0.75F;
  auto transform = practice_transform();
  transform.rotation = {{{0.0, -1.0, 0.0}, {1.0, 0.0, 0.0}, {0.0, 0.0, 1.0}}};

  const auto result = assess(scan, transform, PRACTICE_FOOTPRINT, 0.0, PRACTICE_HORIZON);

  ASSERT_EQ(result.coverage, Coverage::Occupied);
  EXPECT_NEAR(result.nearest_separation_m, 0.555, 0.0001);
}
}  // namespace
}  // namespace uamc_assessment
