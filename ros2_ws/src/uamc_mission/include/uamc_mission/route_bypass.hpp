#ifndef UAMC_MISSION__ROUTE_BYPASS_HPP_
#define UAMC_MISSION__ROUTE_BYPASS_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/bypass.hpp"
#include "uamc_mission/bypass_departure.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/route_steps.hpp"

namespace uamc
{
// A straight stretch of the route where a static obstruction may be passed (T12): an overlay zone of
// kind `bypass_stretch` whose edges run along the route, as route positions.
struct BypassStretch
{
  std::string zone_id;
  double begin_s_m{0.0};
  double end_s_m{0.0};
};

// Every `bypass_stretch` zone of the course the route runs through, in route order. A zone whose
// edges the route does not drive is skipped.
std::vector<BypassStretch> bypass_stretches(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path);

// S-16 (B7): an obstacle in the lane within `hold_distance_m` (the swept contact) while the car is
// outside every bypass stretch holds the run with a reason, as a standing constraint beside the live
// handlers. Inside a stretch the bypass handler owns the obstacle. Empty otherwise.
std::optional<Proposal> lane_obstacle_hold(
  const std::vector<BypassStretch> & stretches, double along_m, std::optional<double> contact_m,
  double hold_distance_m);

// Throws std::invalid_argument when a signal, roundabout, crosswalk or stop line step's line
// (`s_m`) or stop point (`hold_s_m`) lies within a bypass stretch [begin_s_m, end_s_m]. The runner
// makes steps live one after another, so it would not be live while the bypass is (S-17).
void refuse_crossings_in_bypass(
  const std::vector<RouteStep> & steps, const std::vector<BypassStretch> & stretches);

// What a bypass must never overlap: every bus-lane zone (its polygon, and a lane-wide rectangle
// along each of its edges), every crosswalk's zone, each junction and each roundabout's ring zone.
std::vector<KeepOutPolygon> bypass_keep_out(const uamc_course::CourseSnapshot & course);

enum class RouteBypassPhase {Watch, Wait, Bypass, Verify};

// Whether the car is settled back on the lane after the bypass: its lateral offset and heading error
// both within tolerance on every tick for `persistence_ns` (a heading swinging through zero passes a
// single-tick check). An out-of-tolerance tick restarts the persistence.
class RouteAlignmentSettle
{
public:
  RouteAlignmentSettle(double lateral_m, double heading_rad, std::int64_t persistence_ns)
  : lateral_m_(lateral_m), heading_rad_(heading_rad), persistence_ns_(persistence_ns) {}

  bool update(std::int64_t now_ns, double lateral_m, double heading_rad);
  void reset() {within_since_ns_.reset();}

private:
  double lateral_m_;
  double heading_rad_;
  std::int64_t persistence_ns_;
  std::optional<std::int64_t> within_since_ns_;
};

struct RouteBypassConfig
{
  double cruise_mps{0.16};
  double bypass_speed_mps{kBypassSpeedMps};
  double return_speed_mps{kBypassReturnSpeedMps};
  // The car holds when the obstruction is this far ahead of its front (Basic's `bypass_hold_distance_m`).
  double hold_distance_m{0.5};
  // The stretch must hold the whole bypass and this much more.
  double length_margin_m{0.10};
};

// The obstruction bypass of a route task (REQ-BASIC-03 on a route, REQ-ROUTE-05): the maneuver of
// Basic's `BypassHandler` (approach, hold, bypass, verify the return) for a stretch of the course
// route. The bypass is the same `BypassReference`, built from the route's line in place of the
// camera's lane, and the rules are the same: the car holds short of the obstruction, goes only when
// the footprint's path out and back (the oncoming side) is observed clear since the hold began, and
// otherwise holds. It also holds when the stretch is too short to finish the bypass inside it, and
// when the bypass would enter a bus lane, crosswalk or junction (`RouteEvidence::bypass_refusal`).
// Outside an obstruction it asks for nothing. Pure logic, stepped with injected time.
class RouteBypassHandler : public RuleHandler<RouteEvidence>
{
public:
  RouteBypassHandler(BypassStretch stretch, RouteBypassConfig config)
  : stretch_(std::move(stretch)), config_(config) {}
  const char * id() const override;
  HandlerKind kind() const override {return HandlerKind::Maneuver;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  Settlement settle(
    const HandlerInput & input, const RouteEvidence & evidence, const TaskDecision & outcome) override;
  bool done() const override {return done_;}

  RouteBypassPhase phase() const {return phase_;}
  // The route position the bypass departed at; meaningful from the Bypass phase on.
  double departure_s_m() const {return departure_s_m_;}
  const BypassStretch & stretch() const {return stretch_;}

private:
  Proposal fault(const char * reason) const;
  Proposal drive(double speed_mps, const char * phase, const char * activity, const char * reason) const;
  Proposal wait(const char * phase, const char * activity, const char * reason) const;

  BypassStretch stretch_;
  RouteBypassConfig config_;
  RouteBypassPhase phase_{RouteBypassPhase::Watch};
  bool done_{false};
  bool awaiting_departure_{false};
  double departure_s_m_{0.0};
  double bypass_length_m_{0.0};
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_BYPASS_HPP_
