#pragma once

#include <cstdint>
#include <deque>
#include <map>
#include <string>

#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/task_state.hpp"

namespace uamc
{
// Text for the course session's task panel. Each function takes the latest message (or null if
// none was ever received) and whether it is still current; a missing topic reads "no data" (an
// older recording has none of these topics) and a stale one is shown as the last known value.
// Plain text, no widgets, so the wording is unit tested.
enum class Freshness { Never, Stale, Current };

std::string task_text(const uamc_interfaces::msg::TaskState * message, Freshness freshness);
std::string decision_text(const uamc_interfaces::msg::DecisionRecord * message, Freshness freshness);
std::string progress_text(const uamc_interfaces::msg::RouteProgress * message, Freshness freshness);
// Per movement: its state, the signal head, how long it has been in that state, and who said so
// (the truth observer in the simulator). `now_ns` is the clock the stamps use.
std::string signals_text(
  const uamc_interfaces::msg::SignalObservation * message, Freshness freshness, int64_t now_ns);

// One state per signal head (overlay signal ID), for colouring the head and its stop line. A head
// with movements in different states reads as the first non-UNKNOWN state in message order.
std::map<std::string, uint8_t> signal_states(const uamc_interfaces::msg::SignalObservation & message);

// "truth (truth_observer)", "camera (observation_node)", ...
std::string source_label(const uamc_interfaces::msg::ObservationMeta & meta);

// The landmarks the car has crossed, newest last. Observed-but-not-crossed events are not passes.
class LandmarkLog
{
public:
  explicit LandmarkLog(std::size_t capacity = 6) : capacity_(capacity) {}
  void add(const uamc_interfaces::msg::LandmarkEvent & event);
  std::size_t size() const {return passes_.size();}
  void clear() {passes_.clear();}
  std::string text(int64_t now_ns) const;

private:
  struct Pass
  {
    std::string label;
    std::string source;
    int64_t stamp_ns{};
  };
  std::size_t capacity_;
  std::deque<Pass> passes_;
};
}  // namespace uamc
