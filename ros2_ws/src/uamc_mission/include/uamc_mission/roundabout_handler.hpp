#ifndef UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_
#define UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_

#include <optional>
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_mission/rule_handler.hpp"
#include "uamc_mission/signal_handler.hpp"
#include "uamc_mission/stop_target.hpp"

namespace uamc
{
struct RoundaboutRoute
{
  ExpectedStop line;
  std::string roundabout_id;
  std::string ring_zone_id;
};

// Bind the roundabout whose entry edge the route drives and whose entry has a yield line, to that
// line and the ring zone. Empty when the route has no such entry or the ring has no zone.
std::optional<RoundaboutRoute> roundabout_route(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path,
  const std::vector<uamc_course::EdgeId> & edges);

// Yield to the ring (D9): before the yield line, hold while the ring zone is occupied, unknown,
// stale or not fully observed; go on a fresh, clear observation. Past the line the handler never
// holds again and hands on. The ring arc and the exit are the route's own.
class RoundaboutHandler : public RuleHandler<RouteEvidence>
{
public:
  RoundaboutHandler(ExpectedStop line, double stop_distance_m, double cruise_mps,
    double footprint_front_m, std::int64_t evidence_timeout_ns)
  : line_(line), stop_distance_m_(stop_distance_m), cruise_mps_(cruise_mps),
    footprint_front_m_(footprint_front_m), evidence_timeout_ns_(evidence_timeout_ns) {}
  const char * id() const override {return "roundabout";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return entered_;}

private:
  ExpectedStop line_;
  double stop_distance_m_;
  double cruise_mps_;
  double footprint_front_m_;
  std::int64_t evidence_timeout_ns_;
  bool entered_{false};
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUNDABOUT_HANDLER_HPP_
