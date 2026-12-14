#include "task_state_publisher.hpp"

#include <utility>

#include "uamc_mission/decision_record.hpp"

namespace uamc
{
TaskStatePublisher::TaskStatePublisher(
  rclcpp::Node & node, std::string task_id, const CourseContext & course)
: task_id_(std::move(task_id)), course_revision_(course.revision()),
  states_(node.create_publisher<State>("/mission/task_state", 10)),
  records_(node.create_publisher<uamc_interfaces::msg::DecisionRecord>(
      "/mission/decision_record", 10))
{
}

void TaskStatePublisher::start()
{
  epoch_ = 0;
  epoch_since_ = rclcpp::Time{};
  last_.reset();
}

void TaskStatePublisher::publish(
  const rclcpp::Time & time, State state, const ArbiterResult & arbiter,
  uamc::task::Source reference_source, const std::string & reference_reason)
{
  if (!last_ || last_->handler != state.handler || last_->phase_id != state.phase_id ||
    last_->hold != state.hold)
  {
    ++epoch_;
    epoch_since_ = time;
  }
  last_ = Key{state.handler, state.phase_id, state.hold};
  state.header.stamp = time;
  state.header.frame_id = "base_link";
  state.task_id = task_id_;
  state.course_revision = course_revision_;
  state.epoch = epoch_;
  state.epoch_since = epoch_since_;
  states_->publish(state);
  records_->publish(make_decision_record(
      state.header.stamp, state.identity, task_id_, course_revision_, epoch_, arbiter, state.hold,
      reference_source,
      reference_reason.empty() ? state.reason : state.reason + " (" + reference_reason + ")"));
}

void TaskStatePublisher::publish_run_record(
  const rclcpp::Time & time, const uamc_interfaces::msg::RunIdentity & identity,
  const char * reason, bool fault, uamc::task::Source reference_source)
{
  Proposal proposal;
  if (fault) {
    proposal = Proposal::faulted("run", HandlerKind::Constraint, reason);
  } else {
    proposal.handler = "run";
    proposal.phase = "holding";
    proposal.hold = HoldDirective::Wait;
    proposal.narrative = {"holding", reason};
  }
  const auto arbiter = arbitrate({proposal}, 0.0, 0.0);
  records_->publish(make_decision_record(
      time, identity, task_id_, course_revision_, epoch_, arbiter, true, reference_source, reason));
}

void TaskStatePublisher::publish_idle(
  const rclcpp::Time & time, const std::string & session_id, const std::string & reason)
{
  State state;
  state.header.stamp = time;
  state.header.frame_id = "base_link";
  state.identity.session_id = session_id;
  state.task_id = task_id_;
  state.state = State::STATE_HOLD;
  state.hold = true;
  state.reason = reason;
  states_->publish(state);
}
}  // namespace uamc
