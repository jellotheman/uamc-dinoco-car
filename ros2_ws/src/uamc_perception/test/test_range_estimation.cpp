// Range from known size and from the LiDAR (T8b, D5), through the shared camera model.
#include <cmath>

#include "gtest/gtest.h"

#include "observation_fixture.hpp"
#include "range_estimation.hpp"

namespace uamc::observation
{
namespace
{

TEST(KnownSizeRange, ASixCentimetreSignAheadIsPlacedWithinAFewCentimetres)
{
  const auto camera = sim_camera();
  for (const double ahead : {0.8, 1.0, 1.5}) {
    const auto box = sign_box(camera, ahead, 0.0, 0.20, 0.06);
    const auto placed = place_by_known_size(camera, box, 0.06);
    ASSERT_TRUE(placed.valid) << placed.reason;
    EXPECT_NEAR(placed.ahead_m, ahead, 0.03 * ahead);
    EXPECT_NEAR(placed.left_m, 0.0, 0.03);
    EXPECT_NEAR(placed.range_m, ahead, 0.03 * ahead);
    EXPECT_NEAR(placed.bearing_rad, 0.0, 0.03);
  }
}

TEST(KnownSizeRange, ASignToTheLeftHasPositiveLeftAndBearing)
{
  const auto camera = sim_camera();
  const auto box = sign_box(camera, 1.0, 0.25, 0.20, 0.06);
  const auto placed = place_by_known_size(camera, box, 0.06);
  ASSERT_TRUE(placed.valid);
  EXPECT_NEAR(placed.left_m, 0.25, 0.03);
  EXPECT_GT(placed.bearing_rad, 0.0);
  EXPECT_NEAR(placed.bearing_rad, std::atan2(0.25, 1.0), 0.04);
}

TEST(KnownSizeRange, StandardDeviationGrowsWithTheSquareOfTheRange)
{
  const auto camera = sim_camera();
  const auto near_one = place_by_known_size(camera, sign_box(camera, 0.6, 0.0, 0.20, 0.06), 0.06);
  const auto far_one = place_by_known_size(camera, sign_box(camera, 1.2, 0.0, 0.20, 0.06), 0.06);
  ASSERT_TRUE(near_one.valid && far_one.valid);
  EXPECT_GT(near_one.variance_m2, 0.0);
  // Depth error is Z^2 * sigma / (f * H), so the variance goes with Z^4 (the depth is about the
  // distance ahead of the camera, 0.23 m forward of the rear axle).
  const double expected = std::pow((1.2 - 0.23) / (0.6 - 0.23), 4.0);
  EXPECT_NEAR(far_one.variance_m2 / near_one.variance_m2, expected, 0.15 * expected);
}

TEST(KnownSizeRange, ATwentyFourCentimetreHousingIsPlacedFartherAtTheSameSize)
{
  const auto camera = sim_camera();
  const auto housing = sign_box(camera, 2.0, 0.0, 0.12, 0.24);
  const auto placed = place_by_known_size(camera, {housing.cx, housing.cy, housing.width / 4.0, housing.height}, 0.24);
  ASSERT_TRUE(placed.valid);
  EXPECT_NEAR(placed.ahead_m, 2.0, 0.08);
}

// S1 (stage B review): a box touching the top or bottom edge is truncated, so its height says
// nothing about the range.
TEST(KnownSizeRange, ABoxCutByTheTopOrBottomImageEdgeIsRefused)
{
  const auto camera = sim_camera();
  KnownSizeOptions options;
  options.image_height_px = 480;
  const PixelBox whole{320.0, 240.0, 20.0, 40.0};
  EXPECT_TRUE(place_by_known_size(camera, whole, 0.24, options).valid);
  const PixelBox top{320.0, 20.0, 20.0, 40.0};      // y from 0 to 40
  const PixelBox bottom{320.0, 460.0, 20.0, 40.0};  // y from 440 to 480
  for (const PixelBox & box : {top, bottom}) {
    const auto placed = place_by_known_size(camera, box, 0.24, options);
    EXPECT_FALSE(placed.valid);
    EXPECT_NE(placed.reason.find("edge"), std::string::npos) << placed.reason;
  }
  // 3 px clear of the edge is whole; without an image height the rule cannot apply.
  EXPECT_TRUE(place_by_known_size(camera, PixelBox{320.0, 26.0, 20.0, 40.0}, 0.24, options).valid);
  EXPECT_TRUE(place_by_known_size(camera, top, 0.24).valid);
}

TEST(KnownSizeRange, ABoxTooSmallIsRefusedWithAReason)
{
  const auto camera = sim_camera();
  const auto placed = place_by_known_size(camera, {320, 240, 3, 3}, 0.06);
  EXPECT_FALSE(placed.valid);
  EXPECT_NE(placed.reason.find("small"), std::string::npos);
}

TEST(KnownSizeRange, NonsenseInputsAreRefused)
{
  auto camera = sim_camera();
  EXPECT_FALSE(place_by_known_size(camera, {320, 240, 20, 20}, 0.0).valid);
  EXPECT_FALSE(place_by_known_size(camera, {320, 240, 20, std::nan("")}, 0.06).valid);
  camera.calibration.fy = 0.0;
  EXPECT_FALSE(place_by_known_size(camera, {320, 240, 20, 20}, 0.06).valid);
}

TEST(KnownSizeRange, UsesTheCalibrationsDistortion)
{
  // A strongly distorted lens moves an off-centre box: the placement must differ from the
  // pinhole answer, in the direction of the undistorted ray (barrel: the true point is farther
  // out than it appears).
  auto camera = sim_camera();
  const auto box = sign_box(camera, 1.0, 0.45, 0.20, 0.06);
  const auto pinhole = place_by_known_size(camera, box, 0.06);
  camera.calibration.distortion = {-0.3, 0.1, 0.0, 0.0, 0.0};
  const auto distorted = place_by_known_size(camera, box, 0.06);
  ASSERT_TRUE(pinhole.valid && distorted.valid);
  EXPECT_NE(pinhole.left_m, distorted.left_m);
}

// ---- LiDAR ----

TEST(LidarRange, BoxSpanBracketsTheBearingOfTheObject)
{
  const auto camera = sim_camera();
  // A 0.2 m wide thing at 1.0 m ahead of the camera, on the car's line.
  const auto left = project(camera, 1.23, 0.10, 0.10);
  const auto right = project(camera, 1.23, -0.10, 0.10);
  const PixelBox box{0.5 * (left.first + right.first), left.second, std::abs(left.first - right.first), 80};
  const auto span = box_bearing_span(camera, box);
  ASSERT_TRUE(span.valid);
  EXPECT_NEAR(span.origin_x, 0.23, 1e-6);
  EXPECT_NEAR(span.left_rad, std::atan2(0.10, 1.0), 0.01);
  EXPECT_NEAR(span.right_rad, -std::atan2(0.10, 1.0), 0.01);
}

TEST(LidarRange, ScanPointsKeepOnlyUsableReturnsInBaseLink)
{
  uamc_assessment::Scan scan;
  scan.angle_min = 0.0F;
  scan.angle_increment = static_cast<float>(M_PI / 2.0);
  scan.range_min = 0.1F;
  scan.range_max = 5.0F;
  scan.ranges = {1.0F, std::numeric_limits<float>::infinity(), 0.05F, 2.0F};
  uamc_assessment::ScanTransform base_from_scan;
  base_from_scan.origin_x = 0.1;
  const auto points = scan_points(scan, base_from_scan);
  ASSERT_EQ(points.size(), 2u);
  EXPECT_NEAR(points[0].x, 1.1, 1e-6);   // straight ahead, 1 m, scan origin 0.1 m forward
  EXPECT_NEAR(points[0].y, 0.0, 1e-6);
  EXPECT_NEAR(points[1].x, 0.1, 1e-6);   // 270 degrees: right of the car
  EXPECT_NEAR(points[1].y, -2.0, 1e-6);
}

std::vector<BodyPoint> wall(double x, double y_from, double y_to, double step = 0.02)
{
  std::vector<BodyPoint> points;
  for (double y = y_from; y <= y_to + 1e-9; y += step) {points.push_back({x, y});}
  return points;
}

TEST(LidarRange, TheNearestClusterInsideTheSpanIsTheObject)
{
  BearingSpan span{true, -0.1, 0.1, 0.23, 0.0};
  auto points = wall(1.30, -0.09, 0.09);          // the object, 1.07 m from the camera
  const auto behind = wall(3.0, -0.5, 0.5);       // a wall behind it
  points.insert(points.end(), behind.begin(), behind.end());
  const auto placed = place_by_lidar(points, span);
  ASSERT_TRUE(placed.valid) << placed.reason;
  EXPECT_NEAR(placed.ahead_m, 1.30, 0.02);
  EXPECT_NEAR(placed.left_m, 0.0, 0.02);
  EXPECT_NEAR(placed.range_m, 1.30, 0.02);
  EXPECT_GE(placed.points, 5u);
  EXPECT_GT(placed.variance_m2, 0.0);
}

TEST(LidarRange, AnOffsetObjectReportsItsBearing)
{
  const BearingSpan span{true, 0.15, 0.35, 0.0, 0.0};
  const auto points = wall(1.0, 0.25, 0.30);
  const auto placed = place_by_lidar(points, span);
  ASSERT_TRUE(placed.valid);
  EXPECT_GT(placed.bearing_rad, 0.15);
  EXPECT_NEAR(placed.bearing_rad, std::atan2(0.275, 1.0), 0.03);
}

TEST(LidarRange, ReturnsOutsideTheSpanAreIgnored)
{
  const BearingSpan span{true, -0.05, 0.05, 0.0, 0.0};
  const auto placed = place_by_lidar(wall(0.5, 0.5, 0.9), span);  // a near thing to the side
  EXPECT_FALSE(placed.valid);
  EXPECT_FALSE(placed.reason.empty());
}

TEST(LidarRange, AFewStrayReturnsAreNotAnObject)
{
  const BearingSpan span{true, -0.1, 0.1, 0.0, 0.0};
  const std::vector<BodyPoint> stray = {{0.4, 0.0}, {2.0, 0.02}, {2.02, -0.02}, {2.03, 0.0}, {2.01, 0.03}};
  const auto placed = place_by_lidar(stray, span);
  ASSERT_TRUE(placed.valid);
  EXPECT_NEAR(placed.ahead_m, 2.0, 0.05);  // the lone near return is not a cluster
}

TEST(LidarRange, TooFewReturnsIsNotValid)
{
  const BearingSpan span{true, -0.1, 0.1, 0.0, 0.0};
  EXPECT_FALSE(place_by_lidar({{1.0, 0.0}, {1.0, 0.01}}, span).valid);
  EXPECT_FALSE(place_by_lidar({}, span).valid);
  EXPECT_FALSE(place_by_lidar(wall(1.0, -0.05, 0.05), BearingSpan{}).valid);
}

TEST(LidarRange, ThingsBehindTheCarAreNotInTheCameraSpan)
{
  const BearingSpan span{true, -0.1, 0.1, 0.0, 0.0};
  EXPECT_FALSE(place_by_lidar(wall(-1.0, -0.05, 0.05), span).valid);
}

}  // namespace
}  // namespace uamc::observation
