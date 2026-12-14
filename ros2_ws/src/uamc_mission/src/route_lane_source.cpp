#include "uamc_mission/route_lane_source.hpp"

namespace uamc
{
namespace
{
constexpr const char * FALLBACK = ": steering by the course reference";

SourceChoice course(const std::string & why)
{
  return {uamc::task::Source::CourseReference, why + FALLBACK};
}

bool inside_a_span(
  const std::vector<uamc_course::LaneSpan> & spans, const LaneSourceLimits & limits, double s)
{
  for (const auto & span : spans) {
    if (s >= span.begin_s_m + limits.entry_margin_m && s <= span.end_s_m - limits.exit_margin_m) {
      return true;
    }
  }
  return false;
}
}  // namespace

SourceChoice choose_route_source(
  const std::vector<uamc_course::LaneSpan> & spans, const LaneSourceLimits & limits,
  std::optional<double> route_s_m, const LaneFacts & lane, std::int64_t now_ns)
{
  if (!route_s_m) {return course("Route position unavailable");}
  if (!inside_a_span(spans, limits, *route_s_m)) {return course("Outside the painted lane");}
  if (lane.stamp_ns == 0) {return course("Lane observation missing");}
  if (!lane.valid) {return course("Lane observation invalid");}
  if (static_cast<double>(now_ns - lane.stamp_ns) > limits.max_age_s * 1e9) {
    return course("Lane observation stale");
  }
  return {uamc::task::Source::LaneTracker, "Painted lane: steering by the lane camera"};
}
}  // namespace uamc
