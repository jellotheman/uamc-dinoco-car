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
}  // namespace uamc
