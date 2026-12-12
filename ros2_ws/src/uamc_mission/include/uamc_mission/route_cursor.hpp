#ifndef UAMC_MISSION__ROUTE_CURSOR_HPP_
#define UAMC_MISSION__ROUTE_CURSOR_HPP_

#include <cstdint>

namespace uamc
{
// Where the run is on its route. Mission does not estimate it; the course matcher's
// `RouteProgress` becomes this and reaches the handlers through `HandlerInput::route`. Tasks
// without a route (Qualification, Basic) never have one.
//
// `route_s_m`, the distance along the whole route, is the position; the edge and the distance along
// it are a view of the same place that cannot tell two passes of one edge apart (a loop route), so
// a handler that needs the pass uses `route_s_m`. `status` is the matcher's (`RouteProgress::`
// UNINITIALISED .. LOST), so a handler that needs a trusted position can see how far to trust it.
struct RouteCursor
{
  std::uint16_t edge_id{0};
  double s_m{0.0};
  double route_s_m{0.0};
  std::uint8_t status{0};

  // The matcher is LOCALISED (`RouteProgress::LOCALISED`; checked against the message in
  // route_progress_cursor.hpp): the only status a handler may take a position from.
  constexpr bool localised() const {return status == 2;}
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_CURSOR_HPP_
