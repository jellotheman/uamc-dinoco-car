#include "uamc_mission/roundabout_handler.hpp"

#include <algorithm>
#include <cmath>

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

Proposal RoundaboutHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  if (route_valid && input.along_track_m + footprint_front_m_ >= line_.route_s_m) {
    entered_ = true;
  }
  const StopTargetLimits limits;
  const auto target = decide_stop_target(std::nullopt, line_, input, limits);
  const bool clear = evidence.ring == uamc_assessment::Coverage::Clear &&
    evidence.ring_stamp_ns > 0 && evidence.ring_stamp_ns <= input.now_ns &&
    input.now_ns - evidence.ring_stamp_ns <= evidence_timeout_ns_;
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "approach_roundabout";
  if (!entered_ && (!route_valid || !target.distance_m ||
    (!clear && *target.distance_m <= stop_distance_m_)))
  {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = route_valid ?
      Narrative{"waiting_ring", "Yielding to the ring"} :
      Narrative{"waiting_route", "Waiting for route position"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = {"approach_roundabout", "Entering the roundabout"};
  }
  return proposal;
}
}  // namespace uamc
