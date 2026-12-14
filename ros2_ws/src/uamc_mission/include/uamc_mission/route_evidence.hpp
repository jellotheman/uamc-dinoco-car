#ifndef UAMC_MISSION__ROUTE_EVIDENCE_HPP_
#define UAMC_MISSION__ROUTE_EVIDENCE_HPP_

#include <cstdint>
#include <map>
#include <optional>
#include <string>

#include "uamc_assessment/assessment.hpp"
#include "uamc_mission/parking_plan.hpp"

namespace uamc
{
enum class SignalAspect {Unknown, Red, Yellow, Green};

// One observed zone: Clear or Occupied only when it was fully observed with a valid confidence
// (`zone_observation`), otherwise Unknown. Freshness is the handler's check, by `stamp_ns`.
struct ZoneEvidence
{
  uamc_assessment::Coverage coverage{uamc_assessment::Coverage::Unknown};
  std::int64_t stamp_ns{0};
};

// The evidence of a route task: signal and junction exit (signal), the yield zones (roundabout
// ring, crosswalks) and the assigned bay (parking). A task fills what its handlers bind.
struct RouteEvidence
{
  SignalAspect signal{SignalAspect::Unknown};
  std::int64_t signal_stamp_ns{0};
  uamc_assessment::Coverage exit{uamc_assessment::Coverage::Unknown};
  std::int64_t exit_stamp_ns{0};
  // The zones the yield handlers bind (YieldHandler: the ring, each crosswalk), by overlay zone ID.
  std::map<std::string, ZoneEvidence> zones;
  // The parking task's assigned bay (ParkingHandler): Clear is free. Unknown covers an unseen,
  // stale or partly seen bay, which is judged by `bay_stamp_ns` like the other observations.
  uamc_assessment::Coverage bay{uamc_assessment::Coverage::Unknown};
  std::int64_t bay_stamp_ns{0};
  // The car's rear axle and the bay's centre in one fixed frame (odom), and the measured speed;
  // each is set only while its source is current.
  std::optional<AxlePose> car;
  std::optional<AxlePose> bay_centre;
  std::optional<double> speed_mps;
  std::int64_t speed_stamp_ns{0};
  // The static obstruction on a bypass stretch (RouteBypassHandler). `scan_current`: a fresh range
  // scan and the car's place on the route are both in hand. `obstacle_contact_m`: how far ahead the
  // car's swept lane first meets something. `bypass`, `bypass_stamp_ns`, `bypass_length_m` and
  // `bypass_steering_rad` describe the candidate bypass (BypassReference) the scan was checked
  // against; `bypass_refusal` names the rule that forbids driving it (null: none). `route_aligned`:
  // the car is back on the route's line.
  bool scan_current{false};
  std::optional<double> obstacle_contact_m;
  uamc_assessment::Coverage bypass{uamc_assessment::Coverage::Unknown};
  std::int64_t bypass_stamp_ns{0};
  std::optional<double> bypass_length_m;
  std::optional<double> bypass_steering_rad;
  const char * bypass_refusal{nullptr};
  bool route_aligned{false};
  // The camera's distance to a stop line ahead (S-22), and its stamp; used only while
  // `StopTargetLimits::route_camera_lines` is on (off until D10 is answered).
  std::optional<double> stop_line_m;
  std::int64_t stop_line_stamp_ns{0};

  // The zone's evidence; Unknown and never observed when it is not here.
  ZoneEvidence zone(const std::string & zone_id) const
  {
    const auto found = zones.find(zone_id);
    return found == zones.end() ? ZoneEvidence{} : found->second;
  }
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_EVIDENCE_HPP_
