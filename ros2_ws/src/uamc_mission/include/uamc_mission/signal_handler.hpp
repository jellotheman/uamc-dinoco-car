#ifndef UAMC_MISSION__SIGNAL_HANDLER_HPP_
#define UAMC_MISSION__SIGNAL_HANDLER_HPP_

#include <map>
#include <optional>
#include <string>

#include "uamc_assessment/assessment.hpp"
#include "uamc_mission/parking_plan.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/stop_target.hpp"

namespace uamc
{
struct SignalRoute
{
  ExpectedStop line;
  std::string signal_id;
  std::string movement_id;
  std::string exit_zone_id;
  double exit_clear_s_m;
};

// Bind the first signal on the route to the movement's consecutive edges and
// the junction-exit zone naming its outbound edge. Ambiguous zones are refused.
std::optional<SignalRoute> signal_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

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
  std::optional<double> stop_line_m;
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

  // The zone's evidence; Unknown and never observed when it is not here.
  ZoneEvidence zone(const std::string & zone_id) const
  {
    const auto found = zones.find(zone_id);
    return found == zones.end() ? ZoneEvidence{} : found->second;
  }
};

class SignalHandler : public RuleHandler<RouteEvidence>
{
public:
  SignalHandler(ExpectedStop line, double stop_distance_m, double cruise_mps,
    double footprint_front_m, std::int64_t evidence_timeout_ns,
    double exit_clear_s_m, double footprint_rear_m)
  : line_(line), stop_distance_m_(stop_distance_m), cruise_mps_(cruise_mps),
    footprint_front_m_(footprint_front_m), evidence_timeout_ns_(evidence_timeout_ns),
    exit_clear_s_m_(exit_clear_s_m), footprint_rear_m_(footprint_rear_m) {}
  const char * id() const override {return "signal";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return done_;}

private:
  ExpectedStop line_;
  double stop_distance_m_;
  double cruise_mps_;
  double footprint_front_m_;
  std::int64_t evidence_timeout_ns_;
  double exit_clear_s_m_;
  double footprint_rear_m_;
  bool entered_{false};
  bool done_{false};
};
// Route end is a task finish, independent of the signal permission.
class RouteFinishHandler : public RuleHandler<RouteEvidence>
{
public:
  RouteFinishHandler(double end_m, double tolerance_m, double cruise_mps)
  : end_m_(end_m), tolerance_m_(tolerance_m), cruise_mps_(cruise_mps) {}
  const char * id() const override {return "route_finish";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence &) override;
  bool done() const override {return false;}

private:
  double end_m_;
  double tolerance_m_;
  double cruise_mps_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__SIGNAL_HANDLER_HPP_
