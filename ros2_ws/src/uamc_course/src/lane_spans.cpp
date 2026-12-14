#include "uamc_course/lane_spans.hpp"

#include <algorithm>
#include <stdexcept>

namespace uamc_course
{
namespace
{
constexpr double JOIN_TOLERANCE_M = 1e-6;

// Contiguous runs of the route on one zone's edges, in route order.
std::vector<LaneSpan> runs_of(
  const CourseSnapshot & course, const ArcLengthPath & path, const Zone & zone)
{
  const auto & edges = course.zone_edges(zone.id);
  std::vector<LaneSpan> runs;
  for (const auto & span : path.spans()) {
    if (std::find(edges.begin(), edges.end(), span.edge) == edges.end()) {continue;}
    if (!runs.empty() && span.s_begin - runs.back().end_s_m <= JOIN_TOLERANCE_M) {
      runs.back().end_s_m = span.s_end;
    } else {
      runs.push_back({zone.id, span.s_begin, span.s_end});
    }
  }
  return runs;
}
}  // namespace

std::vector<LaneSpan> lane_spans(const CourseSnapshot & course, const ArcLengthPath & path)
{
  std::vector<LaneSpan> lanes;
  std::vector<LaneSpan> bypasses;
  for (const auto & zone : course.overlay().zones) {
    if (zone.kind != "lane_following" && zone.kind != "bypass_stretch") {continue;}
    if (zone.kind == "lane_following" && course.zone_edges(zone.id).empty()) {
      throw std::invalid_argument("Lane zone '" + zone.id + "' names no edge");
    }
    auto runs = runs_of(course, path, zone);
    auto & into = zone.kind == "lane_following" ? lanes : bypasses;
    into.insert(into.end(), runs.begin(), runs.end());
  }
  for (const auto & lane : lanes) {
    for (const auto & bypass : bypasses) {
      if (lane.begin_s_m < bypass.end_s_m - JOIN_TOLERANCE_M &&
        bypass.begin_s_m < lane.end_s_m - JOIN_TOLERANCE_M)
      {
        throw std::invalid_argument(
          "Lane zone '" + lane.zone_id + "' overlaps bypass stretch '" + bypass.zone_id + "'");
      }
    }
  }
  std::sort(lanes.begin(), lanes.end(),
    [](const LaneSpan & a, const LaneSpan & b) {return a.begin_s_m < b.begin_s_m;});
  return lanes;
}
}  // namespace uamc_course
