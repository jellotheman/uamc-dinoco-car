#include "uamc_practice/terminal_driver.hpp"

#include <utility>

namespace uamc
{
TerminalDriver::TerminalDriver(
  std::string run_id, std::string arm_id, std::uint64_t registration_revision)
: run_id_(std::move(run_id)), arm_id_(std::move(arm_id)),
  registration_revision_(registration_revision)
{
}

bool TerminalDriver::can_request() const
{
  return phase_ == Phase::Ready;
}

bool TerminalDriver::begin_request()
{
  if (!can_request()) {
    return false;
  }
  phase_ = Phase::Pending;
  return true;
}

void TerminalDriver::observe_reply(bool accepted)
{
  if (phase_ == Phase::Pending) {
    phase_ = accepted ? Phase::Accepted : Phase::Ready;
  }
}

bool TerminalDriver::confirm_revoked(
  std::uint64_t revision, std::string_view arm_id, std::string_view revoked_run_id)
{
  // Authority retains the previous result through registration and activation.
  // Neither a newer revision alone nor a reused run ID proves revocation.
  if (phase_ == Phase::Committed || revision <= registration_revision_ || arm_id == arm_id_ ||
    revoked_run_id.empty() || revoked_run_id != run_id_)
  {
    return false;
  }
  phase_ = Phase::Committed;
  return true;
}
}  // namespace uamc
