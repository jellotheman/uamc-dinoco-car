#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "uamc_course/speed_spans.hpp"
#include "uamc_mission/route_evidence.hpp"
#include "uamc_mission/rule_handler.hpp"

namespace uamc
{
// A standing speed constraint: enter with the front bumper, leave with a guarded rear bumper.
// A zone at or above cruise caps nothing and cannot raise speed.
class SpeedZoneHandler : public RuleHandler<RouteEvidence>
{
public:
  struct Config
  {
    double cruise_mps;
    double max_speed_mps;
    double footprint_front_m;
    double footprint_rear_m;
    double route_margin_m;
  };
  SpeedZoneHandler(std::vector<uamc_course::SpeedSpan> spans, Config config);
  const char * id() const override {return "speed_zone";}
  HandlerKind kind() const override {return HandlerKind::Constraint;}
  Proposal propose(const HandlerInput & input, const RouteEvidence & evidence) override;
  bool done() const override {return false;}

private:
  std::vector<uamc_course::SpeedSpan> spans_;
  Config config_;
  std::size_t next_{0};
  bool inside_{false};
  std::optional<double> guarded_s_;
  std::optional<std::int64_t> last_ns_;
  std::string reason_;
};
}  // namespace uamc
