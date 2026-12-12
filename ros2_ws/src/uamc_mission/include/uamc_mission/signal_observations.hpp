#ifndef UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_
#define UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_

#include <cmath>
#include <string>

#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_mission/signal_handler.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
// Resolve exactly one matching movement and one fully observed exit. A missing,
// invalid or ambiguous item is unknown; freshness is checked by SignalHandler.
inline SignalEvidence signal_observations(
  const uamc_interfaces::msg::SignalObservation & signals,
  const uamc_interfaces::msg::ZoneObservation & zones,
  const std::string & signal_id, const std::string & movement_id, const std::string & exit_id)
{
  SignalEvidence result;
  if (signals.meta.valid) {
    const uamc_interfaces::msg::SignalState * match = nullptr;
    bool ambiguous = false;
    for (const auto & item : signals.signals) {
      if (item.signal_id == signal_id && item.movement_id == movement_id) {
        ambiguous = match != nullptr;
        match = &item;
        if (ambiguous) {break;}
      }
    }
    if (match && !ambiguous && std::isfinite(match->confidence) &&
      match->confidence > 0.0 && match->confidence <= 1.0)
    {
      using State = uamc_interfaces::msg::SignalState;
      switch (match->state) {
        case State::RED: result.signal = SignalAspect::Red; break;
        case State::YELLOW: result.signal = SignalAspect::Yellow; break;
        case State::GREEN: result.signal = SignalAspect::Green; break;
        default: break;
      }
      result.signal_stamp_ns = stamp_ns(signals.header.stamp);
    }
  }
  if (zones.meta.valid) {
    const uamc_interfaces::msg::ZoneState * match = nullptr;
    bool ambiguous = false;
    for (const auto & item : zones.zones) {
      if (item.zone_id == exit_id) {
        ambiguous = match != nullptr;
        match = &item;
        if (ambiguous) {break;}
      }
    }
    if (match && !ambiguous && std::isfinite(match->confidence) &&
      match->confidence > 0.0 && match->confidence <= 1.0 &&
      std::isfinite(match->coverage) && match->coverage == 1.0F)
    {
      using State = uamc_interfaces::msg::ZoneState;
      if (match->occupancy == State::CLEAR) {result.exit = uamc_assessment::Coverage::Clear;}
      if (match->occupancy == State::OCCUPIED) {result.exit = uamc_assessment::Coverage::Occupied;}
      result.exit_stamp_ns = stamp_ns(zones.header.stamp);
    }
  }
  return result;
}
}  // namespace uamc

#endif  // UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_
