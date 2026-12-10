#pragma once

#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <vector>

namespace uamc
{

// Whether a set of named diagnostic statuses (diagnostic_msgs/DiagnosticStatus) says the sensors
// can be believed: every required status has been seen, its newest report is OK (level 0), and
// that report was received no longer than `max_age_s` ago. Anything else (WARN, ERROR, STALE, an
// unknown level, a status never seen, a status gone quiet) distrusts. With no required statuses
// the gate is off and never distrusts.
//
// Receipt time is the caller's local steady clock in nanoseconds, not a message stamp: a status
// that stops arriving must age out even if the publisher's clock stalls, and diagnostics carry
// one array stamp rather than a source time per status. No ROS dependency.
class DiagnosticTrust
{
public:
  DiagnosticTrust(std::vector<std::string> required, double max_age_s)
  : required_(std::move(required)), max_age_s_(max_age_s)
  {
  }

  bool enabled() const {return !required_.empty();}

  // Record a report of `name`. Reports of statuses that are not required are ignored. A later
  // call replaces an earlier one, so the newest report decides.
  void observe(const std::string & name, unsigned char level, std::int64_t received_ns)
  {
    for (const auto & required : required_) {
      if (required == name) {
        latest_[name] = {level, received_ns};
        return;
      }
    }
  }

  // Why the sensors are not trusted at `now_ns`, naming the first required status that fails;
  // nullopt when they are trusted (or the gate is off).
  std::optional<std::string> distrust(std::int64_t now_ns) const
  {
    for (const auto & name : required_) {
      const auto found = latest_.find(name);
      if (found == latest_.end()) {
        return "diagnostic '" + name + "' not received";
      }
      const auto level = found->second.first;
      if (level != 0) {
        return "diagnostic '" + name + "' is " + level_name(level);
      }
      // A receipt time ahead of now (clock restart in a test) is not old.
      if (static_cast<double>(now_ns - found->second.second) > max_age_s_ * 1e9) {
        return "diagnostic '" + name + "' is too old";
      }
    }
    return std::nullopt;
  }

private:
  static std::string level_name(unsigned char level)
  {
    switch (level) {
      case 0: return "OK";
      case 1: return "WARN";
      case 2: return "ERROR";
      case 3: return "STALE";
      default: return "level " + std::to_string(static_cast<int>(level));
    }
  }

  std::vector<std::string> required_;
  double max_age_s_;
  std::map<std::string, std::pair<unsigned char, std::int64_t>> latest_;
};

}  // namespace uamc
