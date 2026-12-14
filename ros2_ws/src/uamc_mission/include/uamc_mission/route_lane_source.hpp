#pragma once
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "uamc_course/lane_spans.hpp"
#include "uamc_task/task_definition.hpp"

namespace uamc
{
// The route rules of the lane source (route_rules.yaml, no code default).
struct LaneSourceLimits
{
  double max_age_s{0.0};
  double entry_margin_m{0.0};
  double exit_margin_m{0.0};
};

// The newest lane observation, as the mission holds it. `stamp_ns` 0: none yet.
struct LaneFacts
{
  std::int64_t stamp_ns{0};
  bool valid{false};
};

// Which reference steers this tick, and why (recorded in the decision record).
struct SourceChoice
{
  uamc::task::Source source{uamc::task::Source::CourseReference};
  std::string reason;
};

// The one choice of a route task's steering source (B8, AR7): the lane camera inside a lane span
// (margins kept) with a valid lane no older than `max_age_s`; otherwise the course reference,
// with the reason.
SourceChoice choose_route_source(
  const std::vector<uamc_course::LaneSpan> & spans, const LaneSourceLimits & limits,
  std::optional<double> route_s_m, const LaneFacts & lane, std::int64_t now_ns);
}  // namespace uamc
