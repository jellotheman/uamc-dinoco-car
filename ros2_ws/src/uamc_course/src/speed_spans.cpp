#include "uamc_course/speed_spans.hpp"

#include <algorithm>

namespace uamc_course
{
namespace
{
constexpr double JOIN_TOLERANCE_M = 1e-6;
}

std::vector<SpeedSpan> speed_spans(const CourseSnapshot & course, const ArcLengthPath & path)
{
  std::vector<SpeedSpan> runs;
  for (const auto & span : path.spans()) {
    const auto limit = course.speed_limits().find(span.edge);
    if (limit == course.speed_limits().end()) {continue;}
    if (!runs.empty() && runs.back().speed_mps == limit->second &&
      span.s_begin - runs.back().end_s_m <= JOIN_TOLERANCE_M)
    {
      runs.back().end_s_m = span.s_end;
      continue;
    }
    for (const auto & zone : course.overlay().zones) {
      if (zone.kind != "speed") {continue;}
      const auto & edges = course.zone_edges(zone.id);
      if (std::find(edges.begin(), edges.end(), span.edge) == edges.end()) {continue;}
      for (const auto & rule : zone.rules) {
        const auto value = rule.params.find("speed_mps");
        if (rule.type == "speed_limit" && value != rule.params.end() &&
          std::stod(value->second) == limit->second)
        {
          runs.push_back({zone.id, span.s_begin, span.s_end, limit->second});
          break;
        }
      }
      if (!runs.empty() && runs.back().begin_s_m == span.s_begin) {break;}
    }
  }
  return runs;
}
}  // namespace uamc_course
