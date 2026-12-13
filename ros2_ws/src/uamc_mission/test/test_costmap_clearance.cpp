#include <gtest/gtest.h>

#include <cmath>
#include <cstdint>
#include <vector>

#include "uamc_mission/costmap_clearance.hpp"

namespace uamc
{
namespace
{
using uamc_assessment::Coverage;
using uamc_assessment::PathSample;
constexpr std::int64_t kNow = 50'000'000'000;
constexpr uamc_assessment::Footprint kCar{0.30, 0.10, 0.125};
constexpr double kHalfPi = 1.5707963267948966;

// 4 m by 3 m at 5 cm in odom from (-1, -1.5): x in [-1, 3), y in [-1.5, 1.5). All free, 0.2 s old.
GridView grid()
{
  GridView view;
  view.frame_id = "odom";
  view.stamp_ns = kNow - 200'000'000;
  view.resolution_m = 0.05;
  view.origin_x_m = -1.0;
  view.origin_y_m = -1.5;
  view.width = 80;
  view.height = 60;
  view.data.assign(80 * 60, 0);
  return view;
}

// Sets the cell that holds (x, y).
void set(GridView & view, double x, double y, std::int8_t value)
{
  const auto col = static_cast<std::uint32_t>(std::floor((x - view.origin_x_m) / view.resolution_m));
  const auto row = static_cast<std::uint32_t>(std::floor((y - view.origin_y_m) / view.resolution_m));
  view.data.at(row * view.width + col) = value;
}

// A straight path along x from the departure, a sample every 1 cm.
std::vector<PathSample> straight(double length_m = 2.5)
{
  std::vector<PathSample> path;
  for (int i = 0; i * 0.01 <= length_m + 1e-9; ++i) {
    path.push_back({i * 0.01, i * 0.01, 0.0, 0.0});
  }
  return path;
}

Coverage check(const GridView & view, CoursePose departure = {0.0, 0.0, 0.0},
  const std::vector<PathSample> & path = straight())
{
  return path_clearance(view, kNow, 1.5, departure, kCar, path).coverage;
}
}  // namespace

TEST(CostmapClearance, AFreeGridIsClear)
{
  EXPECT_EQ(check(grid()), Coverage::Clear);
}

TEST(CostmapClearance, ALethalCellUnderTheSweptFootprintIsOccupied)
{
  auto view = grid();
  set(view, 1.5, 0.0, 100);
  EXPECT_EQ(check(view), Coverage::Occupied);
  // The front of the last footprint: 2.5 m of path plus the 0.30 m front.
  auto end = grid();
  set(end, 2.78, 0.0, 100);
  EXPECT_EQ(check(end), Coverage::Occupied);
}

TEST(CostmapClearance, ALethalCellBesideTheFootprintOrAnInflatedCostIsNot)
{
  auto view = grid();
  set(view, 1.5, 0.30, 100);
  set(view, 1.5, -0.30, 100);
  set(view, 1.0, 0.0, 99);
  set(view, 1.2, 0.05, 50);
  EXPECT_EQ(check(view), Coverage::Clear);
}

TEST(CostmapClearance, AnUnknownCellUnderTheFootprintIsUnknown)
{
  auto view = grid();
  set(view, 2.0, 0.0, -1);
  EXPECT_EQ(check(view), Coverage::Unknown);
}

TEST(CostmapClearance, OccupiedOutranksUnknown)
{
  auto view = grid();
  set(view, 1.0, 0.0, -1);
  set(view, 2.0, 0.0, 100);
  EXPECT_EQ(check(view), Coverage::Occupied);
}

TEST(CostmapClearance, AFootprintThatLeavesTheGridIsUnknown)
{
  EXPECT_EQ(check(grid(), {0.0, 0.0, 0.0}, straight(2.8)), Coverage::Unknown);
}

TEST(CostmapClearance, AStaleGridIsUnknown)
{
  auto view = grid();
  view.stamp_ns = kNow - 2'000'000'000;
  EXPECT_EQ(check(view), Coverage::Unknown);
}

TEST(CostmapClearance, AGridInAnotherFrameRotatedOrMalformedIsUnknown)
{
  auto map = grid();
  map.frame_id = "map";
  EXPECT_EQ(check(map), Coverage::Unknown);
  auto rotated = grid();
  rotated.origin_yaw_rad = 0.1;
  EXPECT_EQ(check(rotated), Coverage::Unknown);
  auto short_data = grid();
  short_data.data.pop_back();
  EXPECT_EQ(check(short_data), Coverage::Unknown);
  EXPECT_EQ(check(grid(), {0.0, 0.0, 0.0}, {{0.0, 0.0, 0.0, 0.0}}), Coverage::Unknown);
}

TEST(CostmapClearance, ThePathIsPlacedAtTheDeparturePoseInOdom)
{
  auto beside = grid();
  set(beside, 1.5, 0.0, 100);
  EXPECT_EQ(check(beside, {0.0, 0.40, 0.0}), Coverage::Clear);
  auto on = grid();
  set(on, 1.5, 0.40, 100);
  EXPECT_EQ(check(on, {0.0, 0.40, 0.0}), Coverage::Occupied);
  // Turned to +y: a 1 m path runs up the y axis.
  auto ahead = grid();
  set(ahead, 0.0, 1.0, 100);
  EXPECT_EQ(check(ahead, {0.0, 0.0, kHalfPi}, straight(1.0)), Coverage::Occupied);
  auto off = grid();
  set(off, 1.0, 0.0, 100);
  EXPECT_EQ(check(off, {0.0, 0.0, kHalfPi}, straight(1.0)), Coverage::Clear);
}
}  // namespace uamc
