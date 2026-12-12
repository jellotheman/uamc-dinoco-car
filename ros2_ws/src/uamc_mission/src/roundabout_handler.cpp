#include "uamc_mission/roundabout_handler.hpp"

#include <algorithm>

namespace uamc
{
std::optional<RoundaboutRoute> roundabout_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges)
{
  std::optional<RoundaboutRoute> selected;
  for (const auto & roundabout : course.overlay().roundabouts) {
    if (roundabout.ring_zone.empty()) {continue;}
    for (const auto & entry : roundabout.entries) {
      if (std::find(edges.begin(), edges.end(), entry.edge) == edges.end()) {continue;}
      for (const auto & stop_line : course.overlay().stop_lines) {
        if (stop_line.edge != entry.edge) {continue;}
        const auto line = expected_stop_ahead(course, path, stop_line.id, 0.0);
        if (!line || line->rule != uamc_course::StopRule::Yield) {continue;}
        if (!selected || line->route_s_m < selected->line.route_s_m) {
          selected = RoundaboutRoute{*line, roundabout.id, roundabout.ring_zone};
        }
      }
    }
  }
  return selected;
}

}  // namespace uamc
