#ifndef UAMC_MISSION__BYPASS_CAR_GUARD_HPP_
#define UAMC_MISSION__BYPASS_CAR_GUARD_HPP_

#include <optional>
#include <vector>

namespace uamc
{
// One detected object in the car's frame (base_link): ahead and to the left, in metres.
struct ObjectSighting
{
  bool car{false};
  double ahead_m{0.0};
  double left_m{0.0};
  bool velocity_valid{false};
  double speed_mps{0.0};
};

// Where a car stops the bypass: ahead of the rear axle up to `ahead_m`, within `half_width_m` to
// either side; a car with a valid velocity at or below `static_speed_mps` counts as static.
struct CarReach
{
  double ahead_m{2.85};
  double half_width_m{0.475};
  double static_speed_mps{0.015};
};

inline constexpr const char * kCarNotBypassed =
  "A detected car is not bypassed until the overtake is built";
inline constexpr const char * kObjectsMissing =
  "Waiting for current object observations before the bypass";

// S-29 (B7): the bypass's refusal for the objects seen, or null. No current observation refuses
// (kObjectsMissing). A car in reach that cannot be classed as static (no valid velocity, moving, or
// placed nowhere) refuses (kCarNotBypassed). The Finale's overtake, the third maneuver adapter, will
// pass such a car where the rules allow it.
const char * bypass_car_refusal(
  const std::optional<std::vector<ObjectSighting>> & sightings, const CarReach & reach);
}  // namespace uamc

#endif  // UAMC_MISSION__BYPASS_CAR_GUARD_HPP_
