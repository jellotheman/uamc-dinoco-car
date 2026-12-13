#ifndef UAMC_MISSION__BYPASS_DEPARTURE_HPP_
#define UAMC_MISSION__BYPASS_DEPARTURE_HPP_

#include <cmath>
#include <cstdint>
#include <optional>

#include "uamc_assessment/assessment.hpp"

namespace uamc
{
// What the Basic and the route bypass handlers share: the speeds of the maneuver and the tests that
// decide the car may depart. Each handler keeps its own phases, wording and extra checks.
inline constexpr double kBypassSpeedMps = 0.10;
inline constexpr double kBypassReturnSpeedMps = 0.06;
// The obstruction counts for the departure while its contact is within the hold distance plus this.
inline constexpr double kBypassDepartureMarginM = 0.10;
// The longest bypass the car will drive.
inline constexpr double kBypassMaxLengthM = 3.0;

inline bool bypass_value_finite(std::optional<double> value)
{
  return value && std::isfinite(*value);
}

// The obstruction is close enough ahead (and in front of the bumper) to depart from the hold.
inline bool bypass_contact_at_departure(std::optional<double> contact_m, double hold_distance_m)
{
  return bypass_value_finite(contact_m) && *contact_m > 0.0 &&
         *contact_m <= hold_distance_m + kBypassDepartureMarginM;
}

// The candidate bypass was observed clear since the hold began, has a usable length and steering.
inline bool bypass_clear_to_depart(
  uamc_assessment::Coverage coverage, std::int64_t stamp_ns,
  std::optional<std::int64_t> hold_started_ns, std::optional<double> length_m,
  std::optional<double> steering_rad)
{
  return coverage == uamc_assessment::Coverage::Clear && hold_started_ns &&
         stamp_ns >= *hold_started_ns && bypass_value_finite(length_m) && *length_m > 0.0 &&
         *length_m <= kBypassMaxLengthM && bypass_value_finite(steering_rad);
}
}  // namespace uamc

#endif  // UAMC_MISSION__BYPASS_DEPARTURE_HPP_
