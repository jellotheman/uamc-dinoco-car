#include "uamc_mission/speed_zone_handler.hpp"

#include <algorithm>
#include <sstream>
#include <utility>

namespace uamc
{
SpeedZoneHandler::SpeedZoneHandler(std::vector<uamc_course::SpeedSpan> spans, Config config)
: spans_(std::move(spans)), config_(config) {}

Proposal SpeedZoneHandler::propose(const HandlerInput & input, const RouteEvidence &)
{
  if (input.route && input.route->localised()) {
    const double s = input.route->route_s_m;
    if (!guarded_s_) {
      guarded_s_ = s;
    } else {
      const double dt = std::max(0.0, (input.now_ns - *last_ns_) / 1e9);
      guarded_s_ = std::min(s, *guarded_s_ + config_.max_speed_mps * dt + 0.02);
    }
    last_ns_ = input.now_ns;
    while (next_ < spans_.size()) {
      const auto & span = spans_[next_];
      if (!inside_ && s + config_.footprint_front_m >= span.begin_s_m - config_.route_margin_m) {
        inside_ = true;
      }
      if (!inside_ || *guarded_s_ - config_.footprint_rear_m < span.end_s_m + config_.route_margin_m) {
        break;
      }
      inside_ = false;
      ++next_;
    }
  }
  Proposal proposal;
  proposal.handler = id();
  proposal.kind = kind();
  proposal.phase = "speed_zone";
  proposal.narrates = false;
  if (inside_ && spans_[next_].speed_mps < config_.cruise_mps) {
    const auto & span = spans_[next_];
    proposal.speed_cap_mps = span.speed_mps;
    std::ostringstream text;
    text << "Speed zone " << span.zone_id << ": " << span.speed_mps << " m/s";
    reason_ = text.str();
    proposal.narrative = {"speed_zone", reason_.c_str()};
  } else {
    proposal.narrative = {"speed_zone", "No speed zone"};
  }
  return proposal;
}
}  // namespace uamc
