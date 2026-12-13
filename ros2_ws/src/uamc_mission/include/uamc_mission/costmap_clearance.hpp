#ifndef UAMC_MISSION__COSTMAP_CLEARANCE_HPP_
#define UAMC_MISSION__COSTMAP_CLEARANCE_HPP_

#include <cstdint>
#include <string>
#include <vector>

#include "uamc_assessment/assessment.hpp"
#include "uamc_mission/bypass.hpp"

namespace uamc
{
// An occupancy grid as nav_msgs/OccupancyGrid carries it, without ROS: row-major cells from the
// origin (the corner of cell 0), -1 unknown, 0 to 100 cost, 100 lethal.
struct GridView
{
  std::string frame_id;
  std::int64_t stamp_ns{0};
  double resolution_m{0.0};
  double origin_x_m{0.0};
  double origin_y_m{0.0};
  double origin_yaw_rad{0.0};
  std::uint32_t width{0};
  std::uint32_t height{0};
  std::vector<std::int8_t> data;
};

struct Clearance
{
  uamc_assessment::Coverage coverage{uamc_assessment::Coverage::Unknown};
  const char * reason{""};
};

// The route bypass's clearance in the local costmap (B7, GC). Each path sample (in the car's frame at
// the departure) is placed at `departure` in odom; the footprint there, grown by half a cell, covers
// every cell whose centre lies in it. Occupied: a covered cell is 100. Unknown: a covered cell is
// -1, part of a grown footprint is off the grid, the grid is older than `max_age_s` at `now_ns`, it
// is not in odom or is rotated, its geometry is unusable, or the path has fewer than two samples.
// Clear otherwise. Occupied outranks Unknown. Inflated costs (1 to 99) are not obstacles.
Clearance path_clearance(
  const GridView & grid, std::int64_t now_ns, double max_age_s, const CoursePose & departure,
  const uamc_assessment::Footprint & footprint,
  const std::vector<uamc_assessment::PathSample> & path);
}  // namespace uamc

#endif  // UAMC_MISSION__COSTMAP_CLEARANCE_HPP_
