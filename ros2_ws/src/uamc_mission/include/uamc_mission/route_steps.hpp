#ifndef UAMC_MISSION__ROUTE_STEPS_HPP_
#define UAMC_MISSION__ROUTE_STEPS_HPP_

#include <cstddef>
#include <optional>
#include <string>
#include <vector>

#include "uamc_mission/route_binding.hpp"
#include "uamc_mission/stop_target.hpp"

namespace uamc
{
// One handler's place on a route task's route (T12): its kind ID, which of that kind's bindings it
// uses (crosswalks have one per pass; the other kinds one), and the route position where it begins
// to act (its line, the bay it inspects, the route end). `hold_s_m` is its stop point when that is
// not its line: a line held short of the crosswalk before it (`hold_short_of_crosswalks`).
struct RouteStep
{
  std::string kind;
  std::size_t binding{0};
  double s_m{0.0};
  std::optional<double> hold_s_m;
  // Set by `route_sequence`: the step is activated together with the one before it.
  bool with_previous{false};
};

// The handler sequence of a route task: the steps of the kinds the task lists, in route order, up
// to and including the first one that finishes the run (parking, or the route end). A step beyond
// the finish is never reached, so it is left out (the crosswalk past the Intermediate bays).
// A step whose stop point lies at or before the place the step before it begins to act is live
// with that step (`with_previous`): the signal that holds short of the crosswalk just before its
// line must be able to hold before the crosswalk's handler hands on at the crosswalk.
std::vector<RouteStep> route_sequence(
  const std::vector<std::string> & task_kinds, std::vector<RouteStep> steps);
// The steps of every bound visit of a signal, roundabout, crosswalk and stop line, in that order
// (route_sequence sorts them), each line first held short of the crosswalks a hold at it would
// stand on (`hold_short_of_crosswalks`; the bindings' lines are updated in place). `zone_ids` are
// the zones the yield handlers read, in step order, each once.
struct FeatureSteps
{
  std::vector<RouteStep> steps;
  std::vector<std::string> zone_ids;
};
FeatureSteps feature_steps(
  std::vector<SignalRoute> & signals, std::vector<RoundaboutRoute> & roundabouts,
  std::vector<CrosswalkRoute> & crosswalks, std::vector<StopLineRoute> & stop_lines,
  const std::vector<RouteSpan> & crossings, double reach_m);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_STEPS_HPP_
