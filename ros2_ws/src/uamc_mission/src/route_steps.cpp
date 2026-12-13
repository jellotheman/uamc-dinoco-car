#include "uamc_mission/route_steps.hpp"

#include <algorithm>

#include "uamc_task/task_definition.hpp"

namespace uamc
{
std::vector<RouteStep> route_sequence(
  const std::vector<std::string> & task_kinds, std::vector<RouteStep> steps)
{
  namespace kinds = uamc::task::handler_kind;
  std::stable_sort(steps.begin(), steps.end(),
    [](const RouteStep & a, const RouteStep & b) {return a.s_m < b.s_m;});
  std::vector<RouteStep> sequence;
  for (auto & step : steps) {
    if (std::find(task_kinds.begin(), task_kinds.end(), step.kind) == task_kinds.end()) {continue;}
    // The same tolerance as a crosswalk's own line (`hold_short_of_crosswalks`).
    step.with_previous = !sequence.empty() && step.hold_s_m &&
      *step.hold_s_m <= sequence.back().s_m + 1e-6;
    sequence.push_back(std::move(step));
    if (sequence.back().kind == kinds::Parking || sequence.back().kind == kinds::RouteFinish) {break;}
  }
  return sequence;
}
FeatureSteps feature_steps(
  std::vector<SignalRoute> & signals, std::vector<RoundaboutRoute> & roundabouts,
  std::vector<CrosswalkRoute> & crosswalks, std::vector<StopLineRoute> & stop_lines,
  const std::vector<RouteSpan> & crossings, double reach_m)
{
  namespace kinds = uamc::task::handler_kind;
  FeatureSteps out;
  const auto hold_short = [&](ExpectedStop & line) {
      line = hold_short_of_crosswalks(line, crossings, reach_m);
      return line.hold_s_m();
    };
  const auto zone = [&](const std::string & id) {
      if (std::find(out.zone_ids.begin(), out.zone_ids.end(), id) == out.zone_ids.end()) {
        out.zone_ids.push_back(id);
      }
    };
  for (std::size_t i = 0; i < signals.size(); ++i) {
    const double hold_s = hold_short(signals[i].line);
    out.steps.push_back({kinds::Signal, i, signals[i].line.route_s_m, hold_s});
  }
  for (std::size_t i = 0; i < roundabouts.size(); ++i) {
    const double hold_s = hold_short(roundabouts[i].line);
    out.steps.push_back({kinds::Roundabout, i, roundabouts[i].line.route_s_m, hold_s});
    zone(roundabouts[i].ring_zone_id);
  }
  for (std::size_t i = 0; i < crosswalks.size(); ++i) {
    const double hold_s = hold_short(crosswalks[i].line);
    out.steps.push_back({kinds::Crosswalk, i, crosswalks[i].line.route_s_m, hold_s});
    zone(crosswalks[i].zone_id);
  }
  for (std::size_t i = 0; i < stop_lines.size(); ++i) {
    const double hold_s = hold_short(stop_lines[i].line);
    out.steps.push_back({kinds::StopLine, i, stop_lines[i].line.route_s_m, hold_s});
    zone(stop_lines[i].zone_id);
  }
  return out;
}
}  // namespace uamc
