#include "uamc_mission/maneuver_path.hpp"

namespace uamc
{
std::optional<ManeuverPath> maneuver_path(
  const ParkingHandler & parking, const AxlePose & car, double pad_m, std::int64_t now_ns)
{
  const auto reference = parking.reverse_reference(car, pad_m);
  if (!reference || reference->points.size() < 2) {
    return std::nullopt;
  }
  return ManeuverPath{reference->points, now_ns};
}

ManeuverPath maneuver_path(const std::vector<BypassTrackingPoint> & points, std::int64_t stamp_ns)
{
  ManeuverPath path;
  path.stamp_ns = stamp_ns;
  path.points.reserve(points.size());
  for (const auto & point : points) {
    path.points.push_back({point.x, point.y});
  }
  return path;
}
}  // namespace uamc
