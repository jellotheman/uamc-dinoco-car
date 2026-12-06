#pragma once

#include <chrono>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <variant>

#include "display_data.hpp"

namespace uamc
{
using SteadyClock = std::chrono::steady_clock;

class OperatorState
{
public:
  static constexpr auto kRequestTimeout = std::chrono::seconds(2);

  struct Idle
  {
  };

  struct PendingService
  {
    uint64_t id{};
    std::string label;
    SteadyClock::time_point started_at{};
    std::function<void()> retire;
    bool direct_stop{false};
  };

  struct PendingStart
  {
    uint64_t id{};
    std::string arm_id;
    SteadyClock::time_point started_at{};
  };

  struct AwaitingStartConfirmation
  {
    std::string arm_id;
  };

  using RequestState = std::variant<Idle, PendingService, PendingStart, AwaitingStartConfirmation>;

  struct ButtonStates
  {
    bool arm{false};
    bool start{false};
    bool stop{true};
    bool reset{false};
  };

  explicit OperatorState(std::string session_id = {});

  void set_session_id(std::string session_id);
  const std::string & session_id() const {return session_id_;}

  const RequestState & request_state() const {return state_;}
  const std::string & status_text() const {return status_text_;}
  const std::string & blocked_start_arm_id() const {return blocked_start_arm_id_;}
  bool has_pending_operation() const;

  bool request_service(
    const std::string & label,
    bool direct_stop,
    bool service_ready,
    bool live_authority,
    SteadyClock::time_point now,
    const std::function<std::function<void()>(uint64_t)> & dispatch);

  void on_service_reply(
    uint64_t request_id,
    const std::string & reply_session_id,
    bool accepted,
    const std::string & reason);

  bool request_start(
    const std::string & arm_id,
    bool live_authority,
    bool action_ready,
    SteadyClock::time_point now,
    const std::function<void(uint64_t)> & dispatch);

  void on_start_goal_response(uint64_t request_id, bool accepted);

  void tick(
    SteadyClock::time_point now,
    const std::optional<AuthorityDisplay> & live_authority,
    const std::optional<MissionDisplay> & mission_result);

  ButtonStates buttons(const std::optional<AuthorityDisplay> & live_authority) const;

private:
  void retire_active_service();
  void confirm_start(
    const std::optional<AuthorityDisplay> & live_authority,
    const std::optional<MissionDisplay> & mission_result);

  std::string session_id_;
  RequestState state_{Idle{}};
  uint64_t next_request_id_{};
  std::string blocked_start_arm_id_;
  std::string status_text_{"Waiting for session status"};
};

bool accept_mission_result(
  const std::optional<MissionDisplay> & current,
  const MissionDisplay & item,
  const std::string & session_id);
}  // namespace uamc
