#include "uamc_mission/signal_handler.hpp"

#include <algorithm>
#include <cmath>

namespace uamc
{
std::optional<SignalRoute> signal_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges)
{
  std::optional<SignalRoute> selected;
  for (const auto & signal : course.overlay().signals) {
    const auto line = expected_stop_ahead(course, path, signal.stop_line, 0.0);
    if (!line || line->rule != uamc_course::StopRule::Signal) {continue;}
    for (const auto & movement : signal.movements) {
      const auto pair = std::adjacent_find(edges.begin(), edges.end(), [&](auto from, auto to) {
          return from == movement.from_edge && to == movement.to_edge;
        });
      if (pair == edges.end()) {continue;}
      const uamc_course::Zone * exit = nullptr;
      for (const auto & zone : course.overlay().zones) {
        if (zone.kind != "junction_exit" ||
          std::find(zone.edges.begin(), zone.edges.end(), movement.to_edge) == zone.edges.end())
        {
          continue;
        }
        if (exit) {return std::nullopt;}
        exit = &zone;
      }
      if (!exit || exit->polygon.empty()) {continue;}
      const auto span = std::find_if(path.spans().begin(), path.spans().end(),
        [&](const auto & candidate) {
          return candidate.edge == movement.to_edge && candidate.s_end > line->route_s_m;
        });
      if (span == path.spans().end()) {continue;}
      double clear_s = span->s_begin;
      for (const auto & point : exit->polygon) {
        clear_s = std::max(clear_s, path.project(point.x, point.y, span->s_begin, span->s_end).s);
      }
      if (!selected || line->route_s_m < selected->line.route_s_m) {
        selected = SignalRoute{*line, signal.id, movement.id, exit->id, clear_s};
      }
    }
  }
  return selected;
}

Proposal SignalHandler::propose(const HandlerInput & input, const RouteEvidence & evidence)
{
  const StopTargetLimits limits;
  const auto target = decide_stop_target(evidence.stop_line_m, line_, input, limits);
  const auto current = [&](std::int64_t stamp) {
      return stamp > 0 && stamp <= input.now_ns && input.now_ns - stamp <= evidence_timeout_ns_;
    };
  const bool route_valid = input.route && input.route->localised() &&
    std::isfinite(input.along_track_m);
  const bool permitted = route_valid && evidence.signal == SignalAspect::Green &&
    current(evidence.signal_stamp_ns) && evidence.exit == uamc_assessment::Coverage::Clear &&
    current(evidence.exit_stamp_ns);
  // Entry is committed at the stop point (Q-2, review 7.2): when the car holds short of a crosswalk,
  // permission lost while it crosses the crosswalk must not stop it there. Without a crosswalk the
  // stop point is the line.
  if (permitted && input.route && input.route->localised() &&
    input.along_track_m + footprint_front_m_ >= line_.hold_s_m())
  {
    entered_ = true;
  }
  if (entered_ && route_valid && input.along_track_m - footprint_rear_m_ >= exit_clear_s_m_) {
    done_ = true;
  }
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "approach_signal";
  if (!entered_ && (!route_valid || !target.distance_m ||
    (!permitted && *target.distance_m <= stop_distance_m_)))
  {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = route_valid ?
      Narrative{"waiting_signal", "Waiting for signal and clear exit"} :
      Narrative{"waiting_route", "Waiting for route position"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = {"approach_signal", "Approaching the signal"};
  }
  return proposal;
}
Proposal RouteFinishHandler::propose(const HandlerInput & input, const RouteEvidence &)
{
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "route_finish";
  if (!input.route || !input.route->localised() || !std::isfinite(input.along_track_m)) {
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"waiting_route", "Waiting for route position"};
  } else if (input.along_track_m >= end_m_ - tolerance_m_) {
    proposal.hold = HoldDirective::FinishWhenStopped;
    proposal.narrative = {"finishing", "Stopping at the route end"};
  } else {
    proposal.speed_cap_mps = cruise_mps_;
    proposal.narrative = {"following_route", "Following the course route"};
  }
  return proposal;
}
}  // namespace uamc
