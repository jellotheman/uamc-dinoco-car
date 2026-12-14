#ifndef UAMC_MISSION__ROUTE_HOLD_GIVE_UP_HPP_
#define UAMC_MISSION__ROUTE_HOLD_GIVE_UP_HPP_

#include <cstdint>
#include <optional>
#include <string>
#include <string_view>
#include <utility>

#include "uamc_mission/arbiter.hpp"

namespace uamc
{
class RouteHoldGiveUp
{
public:
  explicit RouteHoldGiveUp(std::int64_t duration_ns) : duration_ns_(duration_ns) {}

  std::optional<std::string> update(
    std::int64_t now_ns, const TaskDecision & decision, const ArbiterResult & arbiter)
  {
    if (reason_) {return reason_;}
    const std::string_view activity = arbiter.narrative.activity;
    const auto & owner = arbiter.hold_owner;
    const bool eligible = (owner == "signal" && activity == "waiting_signal") ||
      (owner == "crosswalk" && activity == "waiting_crosswalk") ||
      (owner == "stop_line" && activity == "waiting_stop_line") ||
      (owner == "roundabout" && activity == "waiting_ring") ||
      (owner == "bypass" && activity == "wait_bypass") ||
      (owner == "lane_obstacle" && activity == "waiting_obstacle") ||
      (owner == "parking" && activity == "refused_bay");
    if (duration_ns_ == 0 || decision.state != TaskState::Hold ||
      arbiter.hold != HoldDirective::Wait || !eligible)
    {
      began_.reset(); owner_.clear();
      return std::nullopt;
    }
    if (!began_ || owner_ != owner || now_ns < *began_) {
      began_ = now_ns; owner_ = owner;
    }
    if (now_ns - *began_ >= duration_ns_) {reason_ = arbiter.narrative.reason;}
    return reason_;
  }

  const std::optional<std::string> & reason() const {return reason_;}

private:
  std::int64_t duration_ns_;
  std::optional<std::int64_t> began_;
  std::string owner_;
  std::optional<std::string> reason_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__ROUTE_HOLD_GIVE_UP_HPP_
