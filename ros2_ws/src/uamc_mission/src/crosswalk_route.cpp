#include "uamc_mission/crosswalk_route.hpp"

#include <algorithm>
#include <stdexcept>

namespace uamc
{
std::vector<CrosswalkRoute> crosswalk_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  const auto & zones = course.overlay().zones;
  std::vector<CrosswalkRoute> result;
  for (const auto & crosswalk : course.overlay().crosswalks) {
    const auto passes = path.s_of_edge_offset(crosswalk.edge, crosswalk.offset_m);
    if (passes.empty()) {continue;}
    const auto zone = std::find_if(zones.begin(), zones.end(),
      [&](const auto & candidate) {return candidate.id == crosswalk.zone;});
    if (crosswalk.zone.empty() || zone == zones.end() || zone->polygon.empty()) {
      throw std::invalid_argument(
        "Crosswalk '" + crosswalk.id + "' on the route has no zone to observe its crossing in");
    }
    for (const double s : passes) {
      result.push_back({{uamc_course::StopRule::Yield, s}, crosswalk.id, crosswalk.zone});
    }
  }
  std::sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
      return a.line.route_s_m < b.line.route_s_m;
    });
  return result;
}
}  // namespace uamc
