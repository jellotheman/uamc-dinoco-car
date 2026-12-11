#include "uamc_mission/decision_record.hpp"

namespace uamc
{
using Record = uamc_interfaces::msg::DecisionRecord;
using ProposalMsg = uamc_interfaces::msg::HandlerProposal;

Record make_decision_record(
  const builtin_interfaces::msg::Time & stamp, const uamc_interfaces::msg::RunIdentity & identity,
  const std::string & task_id, const std::string & course_revision, std::uint32_t epoch,
  const ArbiterResult & arbiter, bool hold, uamc::task::Source reference_source,
  const std::string & reason)
{
  Record record;
  record.header.stamp = stamp;
  record.header.frame_id = "base_link";
  record.identity = identity;
  record.task_id = task_id;
  record.course_revision = course_revision;
  record.epoch = epoch;
  record.proposals.reserve(arbiter.proposals.size());
  for (const auto & proposal : arbiter.proposals) {
    ProposalMsg message;
    message.handler_id = proposal.handler;
    message.kind = proposal.kind == HandlerKind::Maneuver ?
      ProposalMsg::KIND_MANEUVER : ProposalMsg::KIND_CONSTRAINT;
    message.phase = proposal.phase;
    message.has_speed_cap = proposal.speed_cap_mps.has_value();
    message.speed_cap_mps = proposal.speed_cap_mps.value_or(0.0);
    message.hold = proposal.hold != HoldDirective::ReleaseWhenStopped;
    message.wants_path = proposal.owns_path;
    message.done = proposal.done;
    message.reason = proposal.narrative.reason;
    record.proposals.push_back(std::move(message));
  }
  record.speed_capped = arbiter.speed_capped;
  record.speed_cap_mps = arbiter.speed_capped ? arbiter.speed_mps : 0.0;
  record.cap_owner = arbiter.cap_owner;
  record.hold = hold;
  record.hold_owner = !hold ? "" :
    !arbiter.hold_owner.empty() ? arbiter.hold_owner : arbiter.narrator;
  record.path_owner = arbiter.path_owner.empty() ? "lane" : arbiter.path_owner;
  record.reference_source = uamc::task::to_string(reference_source);
  record.reason = reason;
  return record;
}
}  // namespace uamc
