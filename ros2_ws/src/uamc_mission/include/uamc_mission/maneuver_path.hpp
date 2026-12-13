#ifndef UAMC_MISSION__MANEUVER_PATH_HPP_
#define UAMC_MISSION__MANEUVER_PATH_HPP_

#include <cstdint>
#include <optional>
#include <vector>

#include "uamc_mission/bypass.hpp"
#include "uamc_mission/parking_handler.hpp"
#include "uamc_mission/reference_adapter.hpp"

namespace uamc
{
// The one path a maneuver hands to tracking (Q-4, AR3). The route bypass and the parking maneuver are
// its adapters today; the Finale's overtake will be the third. Points are in the car's frame from the
// rear axle at `stamp_ns`, for a forward tracker: a reverse maneuver hands its path mirrored in x
// (parking_plan.hpp), and the arbiter's `reverse` flag, not the path, makes the car back up.
//
// The rules stay with the maneuver's handler: it alone owns the path (the arbiter refuses two
// owners), it proposes the holds (the hold engine freezes their steering), parking plans only after
// a measured standstill (no path before), and a maneuver with no path hands none, so its caller holds
// with the reason.
struct ManeuverPath
{
  std::vector<BodyPoint> points;
  std::int64_t stamp_ns{0};
};

// Parking: the mirrored reverse path, padded by `pad_m`, while the handler reverses or corrects;
// none before the standstill gate has let it plan, after it, or with fewer than two points.
std::optional<ManeuverPath> maneuver_path(
  const ParkingHandler & parking, const AxlePose & car, double pad_m, std::int64_t now_ns);

// The route bypass: its tracking points (BypassReference::tracking_points), as they are.
ManeuverPath maneuver_path(const std::vector<BypassTrackingPoint> & points, std::int64_t stamp_ns);
}  // namespace uamc

#endif  // UAMC_MISSION__MANEUVER_PATH_HPP_
