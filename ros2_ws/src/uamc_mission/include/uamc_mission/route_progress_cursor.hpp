#ifndef UAMC_MISSION__ROUTE_PROGRESS_CURSOR_HPP_
#define UAMC_MISSION__ROUTE_PROGRESS_CURSOR_HPP_

#include <optional>
#include <string>

#include "uamc_course/graph.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_mission/route_cursor.hpp"

namespace uamc
{
static_assert(
  RouteCursor{0, 0.0, 0.0, uamc_interfaces::msg::RouteProgress::LOCALISED}.localised(),
  "RouteCursor::localised() must follow RouteProgress::LOCALISED");

// Turns the course matcher's `RouteProgress` into the cursor the handlers read
// (`HandlerInput::route`). Mission does not estimate position: it takes the matcher's route
// position (`route_s_m`), its edge and distance along it, and its status. No cursor while the matcher has no position (uninitialised, or lost after
// a rejected snap) or when the edge ID is not a number the overlay can have. Other statuses
// (acquiring, localised, dead reckoning) give the position the matcher believes; a handler that
// needs a trusted one reads the status from the record, not from here.
inline std::optional<RouteCursor> route_cursor_from_progress(
  const uamc_interfaces::msg::RouteProgress & progress)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  if (progress.status == Progress::UNINITIALISED || progress.status == Progress::LOST) {
    return std::nullopt;
  }
  const auto edge = uamc_course::parse_edge_id(progress.edge_id);
  if (!edge) {
    return std::nullopt;
  }
  return RouteCursor{static_cast<std::uint16_t>(*edge), progress.s_m, progress.route_s_m, progress.status};
}
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_PROGRESS_CURSOR_HPP_
