#ifndef UAMC_MISSION__TASK_STATE_PUBLISHER_HPP_
#define UAMC_MISSION__TASK_STATE_PUBLISHER_HPP_

#include <cstdint>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/run_identity.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_mission/arbiter.hpp"
#include "uamc_mission/course_context.hpp"
#include "uamc_mission/task_policy.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
// The reference source mission steers from today: the lane tracker, through the tracker seam.
inline constexpr auto kLaneSource = uamc::task::Source::LaneTracker;

// The fields every task fills the same way: handler, phase, the generic state with its hold flag
// (`hold` is anything but Travel), the progress and the reason. The caller sets the rest (identity,
// `phase_id`, finish status, route cursor, sources) and may replace `state` where its task reads the
// outcome differently (Basic's fault phase).
inline uamc_interfaces::msg::TaskState base_task_state(
  const std::string & handler, const std::string & phase, uamc::TaskState state,
  double progress_m, const std::string & reason)
{
  using Msg = uamc_interfaces::msg::TaskState;
  Msg message;
  message.handler = handler;
  message.phase = phase;
  message.state = state == uamc::TaskState::Finish ? Msg::STATE_FINISH :
    state == uamc::TaskState::Fault ? Msg::STATE_FAULT :
    state == uamc::TaskState::Hold ? Msg::STATE_HOLD : Msg::STATE_TRAVEL;
  message.hold = state != uamc::TaskState::Travel;
  message.progress_m = progress_m;
  message.reason = reason;
  return message;
}

// The one publisher of `/mission/task_state` and `/mission/decision_record` for every task. It
// owns the epoch, so a record and the state of the same tick always carry the same one: a new
// epoch begins when the handler, the phase or the hold differs from the previous tick's (the
// motion authority refuses a state that changes one of them within an epoch; a task with no
// phase machine reports `phase_id` 0, so its epoch counts hold and handler changes). The caller fills in what only
// the task knows: handler, phase, state, hold, progress, finish status, sources, reason.
class TaskStatePublisher
{
public:
  using State = uamc_interfaces::msg::TaskState;

  TaskStatePublisher(rclcpp::Node & node, std::string task_id, const CourseContext & course);

  // A run was admitted: the epoch count starts over.
  void start();
  // One tick's state and its decision record. Sets the header, task, course revision and epoch.
  // `reference_reason`: why this source steers (a route task with lane spans, B8); appended to the
  // decision record's reason in parentheses. Empty: the record's reason is the state's, as before.
  void publish(
    const rclcpp::Time & time, State state, const ArbiterResult & arbiter,
    uamc::task::Source reference_source, const std::string & reference_reason = "");
  // An active tick that decided nothing yet (the tracker is not ready): the record only, from a
  // `run` proposal carrying `reason`, so every active tick is recorded. `fault` marks the one
  // that ends the run. The epoch is the current one; the state is not published, as before.
  void publish_run_record(
    const rclcpp::Time & time, const uamc_interfaces::msg::RunIdentity & identity,
    const char * reason, bool fault, uamc::task::Source reference_source);
  // No run: a hold state for the session, so observers see the task and why it waits.
  void publish_idle(const rclcpp::Time & time, const std::string & session_id, const std::string & reason);

private:
  struct Key
  {
    std::string handler;
    std::uint16_t phase_id;
    bool hold;
  };

  std::string task_id_;
  std::string course_revision_;
  std::uint32_t epoch_{0};
  rclcpp::Time epoch_since_;
  std::optional<Key> last_;
  rclcpp::Publisher<State>::SharedPtr states_;
  rclcpp::Publisher<uamc_interfaces::msg::DecisionRecord>::SharedPtr records_;
};
}  // namespace uamc

#endif  // UAMC_MISSION__TASK_STATE_PUBLISHER_HPP_
