// One route setup for every node (T8f-a, audit finding 3): the parameters, the build, and the
// refusal to start without the car's minimum radius.
#include <map>
#include <stdexcept>
#include <string>
#include <variant>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/course_route.hpp"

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

}  // namespace
}  // namespace uamc_course
