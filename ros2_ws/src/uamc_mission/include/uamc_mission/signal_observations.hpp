#ifndef UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_
#define UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_

#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc
{
// One zone with a valid confidence: occupied when anyone is seen in any part of it (coverage above
// 0), clear only when it is fully observed (coverage exactly 1). A missing, invalid or ambiguous
// zone, or a partly seen one with nobody in it, is unknown. Freshness is the handler's check.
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
      std::isfinite(match->coverage) && match->coverage > 0.0F)
    {
      using State = uamc_interfaces::msg::ZoneState;
      if (match->occupancy == State::CLEAR && match->coverage == 1.0F) {
        result.coverage = uamc_assessment::Coverage::Clear;
      }
      if (match->occupancy == State::OCCUPIED) {result.coverage = uamc_assessment::Coverage::Occupied;}
      if (result.coverage != uamc_assessment::Coverage::Unknown) {
        result.stamp_ns = stamp_ns(zones.header.stamp);
      }
    }
  }
  return result;
}

// Basic's reading of one zone (B9, D-5): nothing when the region check did not report it (Basic
// then leaves its evidence as it is), otherwise the shared reader's coverage. Basic keeps its own
// stamp (the observation's, also for Unknown), which its task-state join reads.
inline std::optional<uamc_assessment::Coverage> basic_zone_coverage(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::string & zone_id)
{
  for (const auto & item : zones.zones) {
    if (item.zone_id == zone_id) {return zone_observation(zones, zone_id).coverage;}
  }
  return std::nullopt;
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

// The zones a route task's yield handlers bind (the roundabout ring, the crosswalks), each
// resolved the same way as a junction exit.
inline std::map<std::string, ZoneEvidence> zone_observations(
  const uamc_interfaces::msg::ZoneObservation & zones, const std::vector<std::string> & zone_ids)
{
  std::map<std::string, ZoneEvidence> result;
  for (const auto & id : zone_ids) {result[id] = zone_observation(zones, id);}
  return result;
}

// Free needs full coverage; only the route LiDAR producer can report a partial occupied bay.
// Freshness is the handler's check.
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
    match->confidence <= 1.0 && std::isfinite(match->coverage) &&
    match->coverage > 0.0F && match->coverage <= 1.0F)
  {
    const bool full = match->coverage == 1.0F;
    const bool route_lidar = bays.meta.source == uamc_interfaces::msg::ObservationMeta::SOURCE_LIDAR &&
      bays.meta.source_id == "observation_node";
    if (match->occupancy == State::FREE && full) {result.bay = uamc_assessment::Coverage::Clear;}
    if (match->occupancy == State::OCCUPIED && (full || route_lidar)) {
      result.bay = uamc_assessment::Coverage::Occupied;
    }
    if (result.bay != uamc_assessment::Coverage::Unknown) {
      result.bay_stamp_ns = stamp_ns(bays.header.stamp);
    }
  }
  return result;
}
}  // namespace uamc

#endif  // UAMC_MISSION__SIGNAL_OBSERVATIONS_HPP_