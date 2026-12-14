#ifndef UAMC_MISSION__YIELD_HANDLER_HPP_
#define UAMC_MISSION__YIELD_HANDLER_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/stop_target.hpp"

namespace uamc
{
// What one binding of the yield rule is called in the record: the handler (its task-definition
// kind ID), its phase, and what it says while it waits and while it goes.
struct YieldWording
{
  const char * id;
  const char * phase;
  Narrative waiting;
  Narrative going;
};

// The one yield-to-zone rule of the route tasks (D9, REQ-ROUTE-03 at a roundabout entry, REQ-BASIC-02
// at a crosswalk on a route; T10, T12). Both bindings give it a line on the route (the yield line, the
// crosswalk's near edge) and the overlay zone the conflict is observed in (the ring, the crossing):
//
//   - before the hold point (the stop distance before the line, less the route margin) it only
//     approaches, at cruise;
//   - at the hold point it holds while the zone is occupied, unknown, partly seen or stale, and
//     goes on a fresh clear observation without stopping. With a release window, a fresh clear
//     observation taken within that distance before the hold point also lets it go (a crosswalk
//     approached out of a turn is seen whole only before the hold point); without one (the
//     roundabout) only an observation at the hold point does;
//   - with a release window, once it has gone, a zone it no longer sees whole (a crosswalk starts at
//     the line, so the camera loses the near part of it in the last 0.1 m) does not stop the car
//     again, but a fresh observation of the zone occupied does, and it then needs a fresh clear
//     one to go. The release expires after the evidence timeout plus the time to drive the window
//     and the stop distance at cruise. Without a window (the roundabout) nothing is kept: every
//     tick it goes only on a fresh clear view;
//   - once the front reaches the stop point (the line, or the near edge of a crosswalk it holds
//     short of) it never holds again, and hands on.
// With `full_stop` (a stop line, REQ-BASIC-01; T12 rules) the car first comes to a full stop at the
// hold point whatever the zone shows: it holds until the hold engine's hold is in force, goes only on
// a fresh clear view taken during that hold (the engine then releases after its measured standstill
// dwell). An ordinary stop line commits after release past the unmargined hold point and hands on
// when the front reaches the line. A stop line held short of a crosswalk still yields up to the
// crosswalk's near edge. A crosswalk with full_stop ends its stop on the window release: a whole
// clear view in the window or during the stop, none occupied since (Q-1, B9).
// It holds for a route position while the route is not localised. Pure logic, stepped with injected
// time.
class YieldHandler : public RuleHandler<RouteEvidence>
{
public:
  YieldHandler(const YieldWording & wording, ExpectedStop line, std::string zone_id,
    double stop_distance_m, double cruise_mps, double footprint_front_m,
    std::int64_t evidence_timeout_ns, double release_window_m = 0.0, bool full_stop = false,
    StopTargetLimits limits = {})
  : wording_(wording), line_(line), zone_id_(std::move(zone_id)), stop_distance_m_(stop_distance_m),
    cruise_mps_(cruise_mps), footprint_front_m_(footprint_front_m),
    evidence_timeout_ns_(evidence_timeout_ns), release_window_m_(release_window_m),
    full_stop_(full_stop), limits_(limits) {}
  const char * id() const override {return wording_.id;}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return entered_;}

private:
  YieldWording wording_;
  ExpectedStop line_;
  std::string zone_id_;
  double stop_distance_m_;
  double cruise_mps_;
  double footprint_front_m_;
  std::int64_t evidence_timeout_ns_;
  double release_window_m_;
  // Released at (or within the window before) the hold point on a fresh clear zone, and not seen
  // occupied since.
  bool released_{false};
  std::int64_t release_stamp_ns_{0};
  bool entered_{false};
  bool full_stop_;
  StopTargetLimits limits_;
  // The full stop: when the hold at the hold point began, and whether the engine has released it.
  std::optional<std::int64_t> stop_hold_ns_;
  bool stopped_{false};
  bool committed_after_stop_{false};
};
}  // namespace uamc

#endif  // UAMC_MISSION__YIELD_HANDLER_HPP_
