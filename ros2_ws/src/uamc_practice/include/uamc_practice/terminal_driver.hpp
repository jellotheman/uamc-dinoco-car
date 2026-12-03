#ifndef UAMC_PRACTICE__TERMINAL_DRIVER_HPP_
#define UAMC_PRACTICE__TERMINAL_DRIVER_HPP_

#include <cstdint>
#include <string>
#include <string_view>

namespace uamc
{
class TerminalDriver
{
public:
  TerminalDriver(std::string run_id, std::string arm_id, std::uint64_t registration_revision);

  bool can_request() const;
  bool begin_request();
  void observe_reply(bool accepted);

  // A service reply only controls retries. Matching authority status is
  // the sole signal to publish the terminal result.
  bool confirm_revoked(
    std::uint64_t revision, std::string_view arm_id, std::string_view revoked_run_id);

private:
  enum class Phase {Ready, Pending, Accepted, Committed};
  std::string run_id_;
  std::string arm_id_;
  std::uint64_t registration_revision_;
  Phase phase_{Phase::Ready};
};
}  // namespace uamc

#endif  // UAMC_PRACTICE__TERMINAL_DRIVER_HPP_
