#ifndef UAMC_MISSION__TEST__BASIC_TEST_PARAMETERS_HPP_
#define UAMC_MISSION__TEST__BASIC_TEST_PARAMETERS_HPP_

#include <vector>

#include "rclcpp/parameter.hpp"

namespace uamc::test
{
// The Basic session parameters a practice mission node needs for the Basic task (the launch
// passes them from the Basic scene; the node has no defaults, T8f-c). Values of the Basic scene a
// session derives (uamc_sim's course_basic.json and the Basic practice overlay).
inline std::vector<rclcpp::Parameter> basic_session_parameters()
{
  return {
    {"basic_stop_marker_distance_m", 0.54},
    {"basic_finish_marker_distance_min_m", 0.44},
    {"basic_finish_marker_distance_max_m", 0.62},
    {"basic_bypass_hold_distance_m", 0.50},
    {"basic_stop_search_limit_m", 0.70},
    {"basic_crosswalk_search_limit_m", 1.24},
    {"basic_obstruction_search_limit_m", 1.18},
    {"basic_finish_search_limit_m", 0.25},
    {"basic_bypass_offset_m", 0.10},
    {"basic_bypass_length_m", 2.55},
    {"basic_bypass_shift_out_end_m", 0.83},
    {"basic_bypass_return_start_m", 1.52},
    {"basic_corridor_half_width_m", 0.325},
    {"basic_intersection_allowed", true},
    {"basic_bypass_allowed", true},
    {"course_intersection_length_m", 0.40},
    {"course_crosswalk_length_m", 0.27},
    {"course_pair_max_skew_s", 0.10},
    {"paint_center_spacing_m", 0.37},
    {"course_intersection_zone_id", "test_intersection"},
    {"course_crosswalk_zone_id", "test_crosswalk"},
  };
}
}  // namespace uamc::test

#endif  // UAMC_MISSION__TEST__BASIC_TEST_PARAMETERS_HPP_
