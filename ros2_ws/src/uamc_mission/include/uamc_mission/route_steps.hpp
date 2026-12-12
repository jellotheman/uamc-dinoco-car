#ifndef UAMC_MISSION__ROUTE_STEPS_HPP_
#define UAMC_MISSION__ROUTE_STEPS_HPP_

#include <cstddef>
#include <string>
#include <vector>

namespace uamc
{
// One handler's place on a route task's route (T12): its kind ID, which of that kind's bindings it
// uses (crosswalks have one per pass; the other kinds one), and the route position where it begins
// to act (its line, the bay it inspects, the route end).
struct RouteStep
{
  std::string kind;
  std::size_t binding{0};
  double s_m{0.0};
};

// The handler sequence of a route task: the steps of the kinds the task lists, in route order, up
// to and including the first one that finishes the run (parking, or the route end). A step beyond
// the finish is never reached, so it is left out (the crosswalk past the Intermediate bays).
std::vector<RouteStep> route_sequence(
  const std::vector<std::string> & task_kinds, std::vector<RouteStep> steps);
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_STEPS_HPP_
