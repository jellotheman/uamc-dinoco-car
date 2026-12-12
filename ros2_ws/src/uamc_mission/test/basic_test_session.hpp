#ifndef UAMC_MISSION__TEST__BASIC_TEST_SESSION_HPP_
#define UAMC_MISSION__TEST__BASIC_TEST_SESSION_HPP_

#include "uamc_mission/basic_policy.hpp"

namespace uamc::test
{
// The Basic numbers the tests run with: the values of the Basic scene a session derives (uamc_sim's `course_basic.json` and the Basic practice overlay) and the
// practice limits, written out once for the tests (the code itself has no defaults, T8f-c).
inline BasicLimits basic_limits()
{
  BasicLimits limits;
  limits.cruise_speed_mps = 0.16;
  limits.standstill_speed_mps = 0.015;
  limits.standstill_dwell_s = 0.45;
  limits.stop_marker_target_m = 0.54;
  limits.finish_marker_near_m = 0.44;
  limits.finish_marker_far_m = 0.62;
  limits.bypass_hold_distance_m = 0.50;
  limits.stop_search_limit_m = 0.70;
  limits.crosswalk_search_limit_m = 1.24;
  limits.obstruction_search_limit_m = 1.18;
  limits.finish_search_limit_m = 0.25;
  limits.intersection_length_m = 0.40;
  limits.crosswalk_length_m = 0.27;
  limits.footprint_rear_m = 0.10;
  limits.footprint_front_m = 0.30;
  limits.intersection_allowed = true;
  limits.bypass_allowed = true;
  return limits;
}
}  // namespace uamc::test

#endif  // UAMC_MISSION__TEST__BASIC_TEST_SESSION_HPP_
