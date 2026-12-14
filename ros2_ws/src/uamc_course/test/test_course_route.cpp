// One route setup for every node (T8f-a, audit finding 3): the parameters, the build, and the
// refusal to start without the car's minimum radius.
#include <algorithm>
#include <filesystem>
#include <fstream>
#include <map>
#include <stdexcept>
#include <sstream>
#include <string>
#include <variant>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/course_route.hpp"
#include "uamc_course/lane_spans.hpp"
#include "uamc_course/speed_spans.hpp"

namespace uamc_course
{
namespace
{

std::string data_path(const std::string & name)
{
  return std::string(UAMC_COURSE_TEST_DATA_DIR) + "/" + name;
}

using Value = std::variant<std::string, std::vector<std::string>, double>;

// The two `declare_parameter` shapes rclcpp offers: one with a default, one without that throws
// when the launch gave nothing (rclcpp's ParameterUninitializedException).
struct FakeNode
{
  std::map<std::string, Value> given;
  std::vector<std::string> declared;

  template<typename T>
  T declare_parameter(const std::string & name, const T & fallback)
  {
    declared.push_back(name);
    const auto it = given.find(name);
    return it == given.end() ? fallback : std::get<T>(it->second);
  }

  template<typename T>
  T declare_parameter(const std::string & name)
  {
    declared.push_back(name);
    const auto it = given.find(name);
    if (it == given.end()) {throw std::runtime_error("parameter '" + name + "' is not set");}
    return std::get<T>(it->second);
  }
};

FakeNode course_node()
{
  FakeNode node;
  node.given = {
    {"graph_file", data_path("Competition_track_graph.graphml")},
    {"overlay_file", data_path("practice_intermediate_section_overlay.yaml")},
    {"route_start_id", std::string("start_route")},
    {"route_via", std::vector<std::string>{"318", "333"}},
    {"route_to", std::string("227")},
    {"route_min_radius_m", 0.411},
  };
  return node;
}

TEST(CourseRoute, NoCourseGivesNoSetupAndNeedsNoRadius)
{
  FakeNode node;
  EXPECT_FALSE(declare_route_setup(node).has_value());
}

TEST(CourseRoute, ACourseWithoutTheMinimumRadiusFailsAtStartup)
{
  auto node = course_node();
  node.given.erase("route_min_radius_m");
  EXPECT_THROW(declare_route_setup(node), std::runtime_error);
}

TEST(CourseRoute, TheDeclaredRadiusAndSpacingReachThePlanner)
{
  auto node = course_node();
  node.given["route_spacing_m"] = 0.1;
  const auto setup = declare_route_setup(node);
  ASSERT_TRUE(setup.has_value());
  EXPECT_DOUBLE_EQ(setup->reference.min_radius_m, 0.411);
  EXPECT_DOUBLE_EQ(setup->reference.spacing_m, 0.1);
  const auto route = build_course_route(*setup);
  ASSERT_TRUE(route.path);
  EXPECT_FALSE(route.edges.empty());
  // Points are `spacing_m` apart: the declared spacing, not a default, shaped the path.
  const auto & points = route.path->points();
  ASSERT_GT(points.size(), 2U);
  EXPECT_NEAR(points[1].s - points[0].s, 0.1, 1e-9);
}

TEST(CourseRoute, ALargerRadiusIsRefusedWhereTheMeasuredOneIsNot)
{
  auto node = course_node();
  const auto setup = *declare_route_setup(node);
  EXPECT_NO_THROW(build_course_route(setup));
  auto wide = setup;
  wide.reference.min_radius_m = 5.0;
  EXPECT_THROW(build_course_route(wide), std::runtime_error);
}

RouteSetup intermediate_setup(const std::string & overlay_file)
{
  RouteSetup setup;
  setup.graph_file = data_path("Competition_track_graph.graphml");
  setup.overlay_file = overlay_file;
  setup.start_id = "start_route";
  setup.via = {"318", "333"};
  setup.to = "227";
  setup.reference.min_radius_m = 0.411;
  setup.reference.spacing_m = 0.05;
  return setup;
}

TEST(SpeedSpans, TheIntermediateRouteDrivesTheRingZoneOnce)
{
  const auto route = build_course_route(intermediate_setup(data_path("practice_intermediate_section_overlay.yaml")));
  const auto spans = speed_spans(*route.course, *route.path);
  const auto ring = std::find_if(spans.begin(), spans.end(), [](const auto & span) {return span.zone_id == "z_ring_speed";});
  ASSERT_NE(ring, spans.end());
  EXPECT_DOUBLE_EQ(ring->speed_mps, 0.5);
  EXPECT_GT(ring->begin_s_m, 8.22);
  EXPECT_LT(ring->end_s_m, 17.68);
  EXPECT_LT(ring->begin_s_m, ring->end_s_m);
}

TEST(SpeedSpans, TheIntermediateRouteHasThePracticeZoneOverTheStopLineAndTheBypass)
{
  const auto route = build_course_route(intermediate_setup(data_path("practice_intermediate_section_overlay.yaml")));
  const auto spans = speed_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 2U);
  EXPECT_EQ(spans[1].zone_id, "z_bottom_road_speed");
  EXPECT_DOUBLE_EQ(spans[1].speed_mps, 0.12);
  EXPECT_NEAR(spans[1].begin_s_m, 21.06, 0.05);
  EXPECT_NEAR(spans[1].end_s_m, 27.45, 0.05);
  EXPECT_LT(spans[1].begin_s_m, 23.13);
  EXPECT_GT(spans[1].end_s_m, 23.13);
  for (const auto & span : route.path->spans()) {
    const auto & edges = route.course->zone_edges("z_bypass_bottom_road");
    if (std::find(edges.begin(), edges.end(), span.edge) != edges.end()) {
      EXPECT_LE(spans[1].begin_s_m, span.s_begin);
      EXPECT_GE(spans[1].end_s_m, span.s_end);
    }
  }
}

TEST(SpeedSpans, TheRoundaboutRouteDrivesOneRingEdge)
{
  auto setup = intermediate_setup(data_path("practice_intermediate_section_overlay.yaml"));
  setup.start_id = "start_ring_318"; setup.via = {"318"}; setup.to = "405";
  const auto route = build_course_route(setup);
  const auto spans = speed_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 1U);
  EXPECT_EQ(spans[0].zone_id, "z_ring_speed");
  EXPECT_DOUBLE_EQ(spans[0].speed_mps, 0.5);
}

TEST(SpeedSpans, TheSignalAndParkingRoutesHaveNone)
{
  auto setup = intermediate_setup(data_path("practice_intermediate_section_overlay.yaml"));
  setup.start_id = "start_bays"; setup.via = {"230"}; setup.to = "226";
  auto route = build_course_route(setup);
  EXPECT_TRUE(speed_spans(*route.course, *route.path).empty());
  setup.start_id = "start_route"; setup.via = {"56"}; setup.to = "330";
  route = build_course_route(setup);
  EXPECT_TRUE(speed_spans(*route.course, *route.path).empty());
}

TEST(SpeedSpans, AChangeOfLimitSplitsARun)
{
  std::ifstream in(data_path("practice_intermediate_section_overlay.yaml"));
  std::stringstream text; text << in.rdbuf();
  auto yaml = text.str();
  const std::string anchor = "  - id: z_lane_north_road\n";
  ASSERT_NE(yaml.find(anchor), std::string::npos);
  yaml.insert(yaml.find(anchor), "  - id: z_lower_speed\n    kind: speed\n    edges: [1371, 1369]\n    rules:\n      - {type: speed_limit, params: {speed_mps: \"0.3\"}}\n");
  const auto path = std::filesystem::temp_directory_path() / "b9b_speed_overlay.yaml";
  std::ofstream(path) << yaml;
  const auto route = build_course_route(intermediate_setup(path.string()));
  const auto spans = speed_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 4U);
  EXPECT_DOUBLE_EQ(spans[3].speed_mps, 0.12);
  EXPECT_DOUBLE_EQ(spans[0].speed_mps, 0.5);
  EXPECT_DOUBLE_EQ(spans[1].speed_mps, 0.3);
  EXPECT_DOUBLE_EQ(spans[2].speed_mps, 0.5);
  EXPECT_NEAR(spans[0].end_s_m, spans[1].begin_s_m, 1e-6);
  EXPECT_NEAR(spans[1].end_s_m, spans[2].begin_s_m, 1e-6);
}

TEST(LaneSpans, TheIntermediateRouteHasThreePaintedRunsOutsideJunctionsRingAndBays)
{
  const auto route = build_course_route(
    intermediate_setup(data_path("practice_intermediate_section_overlay.yaml")));
  const auto spans = lane_spans(*route.course, *route.path);
  ASSERT_EQ(spans.size(), 3U);
  EXPECT_EQ(spans[0].zone_id, "z_lane_junction_south_approach");
  EXPECT_NEAR(spans[0].begin_s_m, 0.00, 0.05);
  EXPECT_NEAR(spans[0].end_s_m, 1.13, 0.05);
  EXPECT_EQ(spans[1].zone_id, "z_lane_ring_318_approach");
  EXPECT_NEAR(spans[1].begin_s_m, 3.11, 0.05);
  EXPECT_NEAR(spans[1].end_s_m, 7.33, 0.05);
  EXPECT_EQ(spans[2].zone_id, "z_lane_north_road");
  EXPECT_NEAR(spans[2].begin_s_m, 12.70, 0.05);
  EXPECT_NEAR(spans[2].end_s_m, 16.83, 0.05);
}

TEST(LaneSpans, TheParkingRouteHasNone)
{
  RouteSetup setup;
  setup.graph_file = data_path("Competition_track_graph.graphml");
  setup.overlay_file = data_path("practice_intermediate_section_overlay.yaml");
  setup.start_id = "start_bays";
  setup.to = "226";
  setup.reference.min_radius_m = 0.411;
  setup.reference.spacing_m = 0.05;
  const auto route = build_course_route(setup);
  EXPECT_TRUE(lane_spans(*route.course, *route.path).empty());
}

TEST(LaneSpans, ALaneZoneOverlappingTheBypassStretchIsRefusedByName)
{
  // A copy of the overlay with one more lane zone on the bypass stretch's edges.
  std::ifstream in(data_path("practice_intermediate_section_overlay.yaml"));
  std::stringstream text;
  text << in.rdbuf();
  auto yaml = text.str();
  const std::string anchor = "  - id: z_lane_north_road\n";
  ASSERT_NE(yaml.find(anchor), std::string::npos);
  yaml.insert(yaml.find(anchor),
    "  - id: z_lane_bad\n    kind: lane_following\n    edges: [1270, 1269]\n    rules:\n      - {type: painted_lane}\n");
  const auto path = std::filesystem::temp_directory_path() / "b8a_lane_overlap_overlay.yaml";
  std::ofstream(path) << yaml;
  const auto route = build_course_route(intermediate_setup(path.string()));
  try {
    lane_spans(*route.course, *route.path);
    FAIL() << "an overlap with the bypass stretch was accepted";
  } catch (const std::invalid_argument & error) {
    EXPECT_NE(std::string(error.what()).find("z_lane_bad"), std::string::npos) << error.what();
  }
}

}  // namespace
}  // namespace uamc_course
