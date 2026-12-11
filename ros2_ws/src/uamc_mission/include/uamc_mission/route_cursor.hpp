#ifndef UAMC_MISSION__ROUTE_CURSOR_HPP_
#define UAMC_MISSION__ROUTE_CURSOR_HPP_

#include <cstdint>

namespace uamc
{
// Where the run is on its route: the edge and the distance along it. Mission does not estimate
// it; the route tracker (T5) turns `RouteProgress` into this and hands it to the handlers
// through `HandlerInput::route`. Tasks without a route (Qualification, Basic) never have one.
struct RouteCursor
{
  std::uint16_t edge_id{0};
  double s_m{0.0};
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_CURSOR_HPP_
