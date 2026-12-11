#include "uamc_mission/run_machine.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace uamc
{
void RouteCursorTracker::clear()
{
  edges_.clear();
  cursor_ = {};
}

void RouteCursorTracker::set_route(std::vector<std::uint16_t> edges)
{
  edges_ = std::move(edges);
  cursor_ = {};
}

void RouteCursorTracker::observe_progress(double progress_m)
{
  if (std::isfinite(progress_m) && progress_m >= cursor_.progress_m) {
    cursor_.progress_m = progress_m;
  }
}

bool RouteCursorTracker::observe_route(std::uint16_t edge_id, double s_m)
{
  if (!std::isfinite(s_m) || s_m < 0.0) {
    return false;
  }
  const auto start = edges_.begin() + static_cast<std::ptrdiff_t>(
    cursor_.on_route ? cursor_.index : 0);
  const auto found = std::find(start, edges_.end(), edge_id);
  if (found == edges_.end()) {
    return false;
  }
  const auto index = static_cast<std::size_t>(found - edges_.begin());
  if (cursor_.on_route && index == cursor_.index && s_m < cursor_.s_m) {
    return false;
  }
  cursor_.on_route = true;
  cursor_.edge_id = edge_id;
  cursor_.index = index;
  cursor_.s_m = s_m;
  return true;
}

const char * to_string(RunState state)
{
  switch (state) {
    case RunState::Idle: return "idle";
    case RunState::Driving: return "driving";
    case RunState::Holding: return "holding";
    case RunState::Finishing: return "finishing";
    case RunState::Faulted: return "faulted";
    case RunState::Ended: return "ended";
  }
  return "";
}

void RunMachine::start()
{
  route_.restart();
  state_ = RunState::Driving;
}

void RunMachine::observe(TaskState decision)
{
  if (!active() || state_ == RunState::Faulted) {
    return;
  }
  switch (decision) {
    case TaskState::Travel: state_ = RunState::Driving; break;
    case TaskState::Hold: state_ = RunState::Holding; break;
    case TaskState::Finish: state_ = RunState::Finishing; break;
    case TaskState::Fault: state_ = RunState::Faulted; break;
  }
}

void RunMachine::end()
{
  state_ = RunState::Ended;
}

bool RunMachine::active() const
{
  return state_ != RunState::Idle && state_ != RunState::Ended;
}
}  // namespace uamc
