#include "operator_state.hpp"

#include <utility>

namespace uamc
{
OperatorState::OperatorState(std::string session_id)
: session_id_(std::move(session_id))
{
}

void OperatorState::set_session_id(std::string session_id)
{
  session_id_ = std::move(session_id);
}

bool OperatorState::has_pending_operation() const
{
  return std::holds_alternative<PendingService>(state_) ||
    std::holds_alternative<PendingStart>(state_);
}

void OperatorState::retire_active_service()
{
  if (auto * pending = std::get_if<PendingService>(&state_)) {
    if (pending->retire) {
      auto retire = std::move(pending->retire);
      pending->retire = {};
      retire();
    }
  }
}

bool OperatorState::request_service(
  const std::string & label,
  bool direct_stop,
  bool service_ready,
  bool live_authority,
  SteadyClock::time_point now,
  const std::function<std::function<void()>(uint64_t)> & dispatch)
{
  retire_active_service();
  state_ = Idle{};
  if (session_id_.empty() || !service_ready || (!direct_stop && !live_authority)) {
    status_text_ = label + " delivery unavailable";
    return false;
  }
  const uint64_t request_id = ++next_request_id_;
  status_text_ = label + " pending";
  state_ = PendingService{request_id, label, now, {}, direct_stop};
  if (dispatch) {
    auto retire = dispatch(request_id);
    if (auto * pending = std::get_if<PendingService>(&state_);
      pending && pending->id == request_id)
    {
      pending->retire = std::move(retire);
    }
  }
  return true;
}

void OperatorState::on_service_reply(
  uint64_t request_id,
  const std::string & reply_session_id,
  bool accepted,
  const std::string & reason)
{
  const auto * pending = std::get_if<PendingService>(&state_);
  if (!pending || pending->id != request_id || reply_session_id != session_id_) {
    return;
  }
  const std::string label = pending->label;
  state_ = Idle{};
  status_text_ = label + (accepted ? " accepted. " : " rejected. ") + reason;
}

bool OperatorState::request_start(
  const std::string & arm_id,
  bool live_authority,
  bool action_ready,
  SteadyClock::time_point now,
  const std::function<void(uint64_t)> & dispatch)
{
  if (!live_authority || !action_ready) {
    status_text_ = "Start delivery unavailable";
    return false;
  }
  if (has_pending_operation() || arm_id.empty() || arm_id == blocked_start_arm_id_) {
    return false;
  }
  retire_active_service();
  const uint64_t request_id = ++next_request_id_;
  blocked_start_arm_id_ = arm_id;
  status_text_ = "Start pending";
  state_ = PendingStart{request_id, arm_id, now};
  if (dispatch) {
    dispatch(request_id);
  }
  return true;
}

void OperatorState::on_start_goal_response(uint64_t request_id, bool accepted)
{
  const auto * pending = std::get_if<PendingStart>(&state_);
  if (!pending || pending->id != request_id) {
    return;
  }
  if (!accepted) {
    state_ = Idle{};
    blocked_start_arm_id_.clear();
    status_text_ = "Start rejected";
  }
}

void OperatorState::confirm_start(
  const std::optional<AuthorityDisplay> & live_authority,
  const std::optional<MissionDisplay> & mission_result)
{
  std::string arm_id;
  if (const auto * pending = std::get_if<PendingStart>(&state_)) {
    arm_id = pending->arm_id;
  } else if (const auto * awaiting = std::get_if<AwaitingStartConfirmation>(&state_)) {
    arm_id = awaiting->arm_id;
  } else {
    return;
  }
  const bool running = live_authority.has_value() &&
    live_authority->arm_id == arm_id &&
    !live_authority->run_id.empty();
  const bool finished = mission_result.has_value() &&
    mission_result->outcome != 0 &&
    mission_result->arm_id == arm_id &&
    !mission_result->run_id.empty();
  if (running || finished) {
    state_ = Idle{};
    status_text_ = finished ?
      "Start confirmed by mission result" :
      "Start confirmed by live authority";
  }
}

void OperatorState::tick(
  SteadyClock::time_point now,
  const std::optional<AuthorityDisplay> & live_authority,
  const std::optional<MissionDisplay> & mission_result)
{
  confirm_start(live_authority, mission_result);
  if (auto * pending = std::get_if<PendingService>(&state_)) {
    if (now - pending->started_at > kRequestTimeout) {
      retire_active_service();
      state_ = Idle{};
      status_text_ = "Command reply unknown. See current run and authority status.";
    }
  } else if (auto * pending_start = std::get_if<PendingStart>(&state_)) {
    if (now - pending_start->started_at > kRequestTimeout) {
      std::string arm_id = pending_start->arm_id;
      state_ = AwaitingStartConfirmation{std::move(arm_id)};
      status_text_ = "Command reply unknown. See current run and authority status.";
    }
  }
}

OperatorState::ButtonStates OperatorState::buttons(
  const std::optional<AuthorityDisplay> & live_authority) const
{
  ButtonStates result;
  result.stop = true;
  if (!live_authority.has_value() || has_pending_operation()) {
    return result;
  }
  result.arm = live_authority->ready && !live_authority->armed && !live_authority->faulted;
  result.start = live_authority->ready && live_authority->armed &&
    live_authority->run_id.empty() && blocked_start_arm_id_ != live_authority->arm_id;
  result.reset = live_authority->ready && live_authority->faulted;
  return result;
}

bool accept_mission_result(
  const std::optional<MissionDisplay> & current,
  const MissionDisplay & item,
  const std::string & session_id)
{
  return item.session_id == session_id && item.outcome != 0 &&
    (!current || (item.run_id != current->run_id && item.stamp_ns > current->stamp_ns));
}
}  // namespace uamc
