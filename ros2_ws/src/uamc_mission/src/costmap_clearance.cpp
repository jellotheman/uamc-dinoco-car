#include "uamc_mission/costmap_clearance.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>

namespace uamc
{
namespace
{
std::int64_t index_in(double value, double origin, double resolution, std::uint32_t count)
{
  const double index = std::floor((value - origin) / resolution);
  return static_cast<std::int64_t>(std::clamp(index, 0.0, static_cast<double>(count) - 1.0));
}
}  // namespace

Clearance path_clearance(
  const GridView & grid, std::int64_t now_ns, double max_age_s, const CoursePose & departure,
  const uamc_assessment::Footprint & footprint,
  const std::vector<uamc_assessment::PathSample> & path)
{
  using uamc_assessment::Coverage;
  if (grid.frame_id != "odom") {
    return {Coverage::Unknown, "Local costmap is not in the odom frame"};
  }
  const double res = grid.resolution_m;
  if (!(res > 0.0) || grid.width == 0 || grid.height == 0 ||
    grid.data.size() != static_cast<std::size_t>(grid.width) * grid.height ||
    !std::isfinite(grid.origin_x_m) || !std::isfinite(grid.origin_y_m) ||
    !(std::abs(grid.origin_yaw_rad) <= 1e-6))
  {
    return {Coverage::Unknown, "Local costmap geometry is unusable"};
  }
  if (static_cast<double>(now_ns - grid.stamp_ns) > max_age_s * 1e9) {
    return {Coverage::Unknown, "Local costmap is stale"};
  }
  if (path.size() < 2) {
    return {Coverage::Unknown, "No bypass path to check"};
  }
  const double grow = res / 2.0;
  const double front = footprint.front + grow;
  const double rear = footprint.rear + grow;
  const double half = footprint.half_width + grow;
  const double x_end = grid.origin_x_m + grid.width * res;
  const double y_end = grid.origin_y_m + grid.height * res;
  const double dc = std::cos(departure.yaw);
  const double ds = std::sin(departure.yaw);
  bool unknown = false;
  for (const auto & sample : path) {
    const double px = departure.x + dc * sample.x_m - ds * sample.y_m;
    const double py = departure.y + ds * sample.x_m + dc * sample.y_m;
    const double yaw = departure.yaw + sample.yaw_rad;
    const double c = std::cos(yaw);
    const double s = std::sin(yaw);
    double min_x = INFINITY, max_x = -INFINITY, min_y = INFINITY, max_y = -INFINITY;
    for (const double lon : {-rear, front}) {
      for (const double lat : {-half, half}) {
        const double x = px + c * lon - s * lat;
        const double y = py + s * lon + c * lat;
        min_x = std::min(min_x, x);
        max_x = std::max(max_x, x);
        min_y = std::min(min_y, y);
        max_y = std::max(max_y, y);
      }
    }
    if (min_x < grid.origin_x_m || min_y < grid.origin_y_m || max_x >= x_end || max_y >= y_end) {
      unknown = true;  // part of the footprint lies outside the window
    }
    const auto c0 = index_in(min_x, grid.origin_x_m, res, grid.width);
    const auto c1 = index_in(max_x, grid.origin_x_m, res, grid.width);
    const auto r0 = index_in(min_y, grid.origin_y_m, res, grid.height);
    const auto r1 = index_in(max_y, grid.origin_y_m, res, grid.height);
    for (auto row = r0; row <= r1; ++row) {
      for (auto col = c0; col <= c1; ++col) {
        const double dx = grid.origin_x_m + (static_cast<double>(col) + 0.5) * res - px;
        const double dy = grid.origin_y_m + (static_cast<double>(row) + 0.5) * res - py;
        const double lon = c * dx + s * dy;
        const double lat = -s * dx + c * dy;
        if (lon < -rear || lon > front || std::abs(lat) > half) {
          continue;
        }
        const auto value = grid.data[static_cast<std::size_t>(row) * grid.width + col];
        if (value >= 100) {
          return {Coverage::Occupied, "Local costmap has an obstacle on the bypass"};
        }
        if (value < 0) {
          unknown = true;
        }
      }
    }
  }
  if (unknown) {
    return {Coverage::Unknown, "Local costmap is unknown on or beyond the bypass"};
  }
  return {Coverage::Clear, ""};
}
}  // namespace uamc
