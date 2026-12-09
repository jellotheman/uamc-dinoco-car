#ifndef UAMC_MISSION__BODY_REFERENCE_HPP_
#define UAMC_MISSION__BODY_REFERENCE_HPP_

#include <cstdint>

#include "uamc_tracking/tracker.hpp"

namespace uamc
{
// A forward reference in the rear-axle frame from points read by `position`
// (x and y in metres). Orientations are not known and stay zero. The stamp is
// the point list's source stamp.
template<typename Points, typename Position>
ReferencePath body_reference(const Points & points, std::int64_t stamp_ns, Position position)
{
  ReferencePath reference;
  reference.stamp_ns = stamp_ns;
  reference.poses.reserve(points.size());
  for (const auto & point : points) {
    reference.poses.push_back({position(point).x, position(point).y, 0.0});
  }
  return reference;
}

// State of a vehicle at the origin of its own body frame, for body-frame
// trackers. `now_ns` is the time reference age is judged at.
inline TrackerState body_state(std::int64_t now_ns)
{
  TrackerState state;
  state.stamp_ns = now_ns;
  return state;
}
}  // namespace uamc

#endif  // UAMC_MISSION__BODY_REFERENCE_HPP_
