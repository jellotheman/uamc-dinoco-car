#include "uamc_mission/crosswalk_route.hpp"

#include <algorithm>
#include <stdexcept>

namespace uamc
{
namespace
{
// The zone a route feature names, or a refusal: a route task cannot check what it cannot observe.
void require_zone(const uamc_course::CourseSnapshot & course, const std::string & zone_id,
  const std::string & what)
{
  const auto & zones = course.overlay().zones;
  const auto zone = std::find_if(zones.begin(), zones.end(),
    [&](const auto & candidate) {return candidate.id == zone_id;});
  if (zone_id.empty() || zone == zones.end() || zone->polygon.empty()) {
    throw std::invalid_argument(what + " on the route has no zone to observe it in");
  }
}
}  // namespace

std::vector<StopLineRoute> stop_line_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<StopLineRoute> result;
  for (const auto & line : course.overlay().stop_lines) {
    if (uamc_course::parse_stop_rule(line.kind) != uamc_course::StopRule::Stop) {continue;}
    const auto passes = path.s_of_edge_offset(line.edge, line.offset_m);
    if (passes.empty()) {continue;}
    require_zone(course, line.zone, "Stop line '" + line.id + "'");
    for (const double s : passes) {
      result.push_back({{uamc_course::StopRule::Stop, s}, line.id, line.zone});
    }
  }
  std::sort(result.begin(), result.end(), [](const auto & a, const auto & b) {
      return a.line.route_s_m < b.line.route_s_m;
    });
  return result;
}

std::vector<CrosswalkRoute> crosswalk_routes(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  std::vector<CrosswalkRoute> result;
  for (const auto & crosswalk : course.overlay().crosswalks) {
    const auto passes = path.s_of_edge_offset(crosswalk.edge, crosswalk.offset_m);
    if (passes.empty()) {continue;}
    require_zone(course, crosswalk.zone, "Crosswalk '" + crosswalk.id + "'");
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
