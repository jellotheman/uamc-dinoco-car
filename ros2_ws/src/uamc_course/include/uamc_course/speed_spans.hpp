#pragma once
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{
/// One run of the route on edges with the same speed limit (B9, S-18). Route arc length, metres.
struct SpeedSpan
{
  std::string zone_id;
  double begin_s_m = 0.0;
  double end_s_m = 0.0;
  double speed_mps = 0.0;
};

/// Every contiguous run of speed-limited edges on the route, split where the limit changes.
std::vector<SpeedSpan> speed_spans(const CourseSnapshot & course, const ArcLengthPath & path);
}  // namespace uamc_course
