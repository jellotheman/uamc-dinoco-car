#ifndef UAMC_MISSION__DECISION_RECORD_HPP_
#define UAMC_MISSION__DECISION_RECORD_HPP_

#include <cstdint>
#include <string>

#include "builtin_interfaces/msg/time.hpp"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/run_identity.hpp"
#include "uamc_mission/arbiter.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
// The tick's `DecisionRecord` (topic `/mission/decision_record`): every live handler's proposal
// and the arbiter's choice. `hold` is the commanded hold (the same value as TaskState.hold),
// which can be set by the hold engine's dwell even when no handler asked for a hold; the owner
// is then the handler whose proposal narrates the tick. `reason` is the status reason.
uamc_interfaces::msg::DecisionRecord make_decision_record(
  const builtin_interfaces::msg::Time & stamp, const uamc_interfaces::msg::RunIdentity & identity,
  const std::string & task_id, const std::string & course_revision, std::uint32_t epoch,
  const ArbiterResult & arbiter, bool hold, uamc::task::Source reference_source,
  const std::string & reason);
}  // namespace uamc

#endif  // UAMC_MISSION__DECISION_RECORD_HPP_
