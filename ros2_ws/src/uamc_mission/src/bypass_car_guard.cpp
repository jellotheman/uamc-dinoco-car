#include "uamc_mission/bypass_car_guard.hpp"

#include <cmath>

namespace uamc
{
const char * bypass_car_refusal(
  const std::optional<std::vector<ObjectSighting>> & sightings, const CarReach & reach)
{
  if (!sightings) {
    return kObjectsMissing;
  }
  for (const auto & object : *sightings) {
    if (!object.car) {
      continue;
    }
    const bool placed = std::isfinite(object.ahead_m) && std::isfinite(object.left_m);
    if (placed && (object.ahead_m < 0.0 || object.ahead_m > reach.ahead_m ||
      std::abs(object.left_m) > reach.half_width_m))
    {
      continue;
    }
    const bool still = object.velocity_valid && std::isfinite(object.speed_mps) &&
      object.speed_mps <= reach.static_speed_mps;
    if (!placed || !still) {
      return kCarNotBypassed;
    }
  }
  return nullptr;
}
}  // namespace uamc
