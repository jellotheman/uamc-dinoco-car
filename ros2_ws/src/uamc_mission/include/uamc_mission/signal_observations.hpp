#ifndef UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_
#define UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_

#include <cmath>
#include <string>

#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_mission/signal_handler.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
struct ZoneEvidence
{
  uamc_assessment::Coverage coverage{uamc_assessment::Coverage::Unknown};
  std::int64_t stamp_ns{0};
};

// One zone, fully observed (coverage exactly 1) with a valid confidence: clear or occupied. A
// missing, invalid, partly seen or ambiguous zone is unknown. Freshness is the handler's check.
inline ZoneEvidence zone_observation(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::string & zone_id)
{
  ZoneEvidence result;
  if (zones.meta.valid) {
    const uamc_interfaces::msg::ZoneState * match = nullptr;
    bool ambiguous = false;
    for (const auto & item : zones.zones) {
      if (item.zone_id == zone_id) {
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
      if (match->occupancy == State::CLEAR) {result.coverage = uamc_assessment::Coverage::Clear;}
      if (match->occupancy == State::OCCUPIED) {result.coverage = uamc_assessment::Coverage::Occupied;}
      result.stamp_ns = stamp_ns(zones.header.stamp);
    }
  }
  return result;
}

// Resolve exactly one matching movement and one fully observed exit. A missing,
// invalid or ambiguous item is unknown; freshness is checked by SignalHandler.
inline RouteEvidence signal_observations(
  const uamc_interfaces::msg::SignalObservation & signals,
  const uamc_interfaces::msg::ZoneObservation & zones,
  const std::string & signal_id, const std::string & movement_id, const std::string & exit_id)
{
  RouteEvidence result;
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
  const auto exit = zone_observation(zones, exit_id);
  result.exit = exit.coverage;
  result.exit_stamp_ns = exit.stamp_ns;
  return result;
}

// The ring zone for the roundabout task, resolved the same way as a junction exit.
inline RouteEvidence ring_observations(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::string & ring_id)
{
  RouteEvidence result;
  const auto ring = zone_observation(zones, ring_id);
  result.ring = ring.coverage;
  result.ring_stamp_ns = ring.stamp_ns;
  return result;
}

// The assigned bay for the parking task: Clear (free) or Occupied only when exactly one matching
// bay state was fully observed with a valid confidence; anything else is unknown. Freshness is
// the handler's check.
inline RouteEvidence bay_observations(
  const uamc_interfaces::msg::BayObservation & bays, const std::string & bay_id)
{
  RouteEvidence result;
  if (!bays.meta.valid) {return result;}
  const uamc_interfaces::msg::BayState * match = nullptr;
  for (const auto & item : bays.bays) {
    if (item.bay_id != bay_id) {continue;}
    if (match) {return result;}
    match = &item;
  }
  using State = uamc_interfaces::msg::BayState;
  if (match && std::isfinite(match->confidence) && match->confidence > 0.0 &&
    match->confidence <= 1.0 && std::isfinite(match->coverage) && match->coverage == 1.0F)
  {
    if (match->occupancy == State::FREE) {result.bay = uamc_assessment::Coverage::Clear;}
    if (match->occupancy == State::OCCUPIED) {result.bay = uamc_assessment::Coverage::Occupied;}
    if (result.bay != uamc_assessment::Coverage::Unknown) {
      result.bay_stamp_ns = stamp_ns(bays.header.stamp);
    }
  }
  return result;
}
}  // namespace uamc

#endif  // UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_