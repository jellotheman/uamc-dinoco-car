#pragma once
#include <string>
#include <vector>

#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{
/// One run of the route on `lane_following` edges: painted lines on both sides, where the lane
/// camera may steer (B8). Route arc length, metres.
struct LaneSpan
{
  std::string zone_id;
  double begin_s_m = 0.0;
  double end_s_m = 0.0;
};

/// Every contiguous run of a `lane_following` zone's edges on the route, in route order. A route
/// that drives a zone twice gets two runs. Throws std::invalid_argument naming the zone when a
/// zone lists no edge, or when a run overlaps a `bypass_stretch` zone's run (the bypass owns it).
std::vector<LaneSpan> lane_spans(const CourseSnapshot & course, const ArcLengthPath & path);
}  // namespace uamc_course
