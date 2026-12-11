#pragma once

#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace uamc_course
{

/// One explicit validation problem. `code` is stable and machine-checkable
/// (for example "overlay.unknown_edge"); `message` is for people.
struct Issue
{
  std::string code;
  std::string message;
};

/// Thrown by loaders and the snapshot builder. Carries every problem found,
/// not only the first.
class CourseError : public std::runtime_error
{
public:
  explicit CourseError(std::vector<Issue> issues)
  : std::runtime_error(join(issues)), issues_(std::move(issues)) {}

  const std::vector<Issue> & issues() const {return issues_;}

  bool has_code(const std::string & code) const
  {
    for (const auto & issue : issues_) {
      if (issue.code == code) {return true;}
    }
    return false;
  }

private:
  static std::string join(const std::vector<Issue> & issues)
  {
    std::string text = std::to_string(issues.size()) + " course problem(s):";
    for (const auto & issue : issues) {text += "\n  [" + issue.code + "] " + issue.message;}
    return text;
  }

  std::vector<Issue> issues_;
};

}  // namespace uamc_course
