#include <algorithm>
#include <cstdio>
#include <memory>
#include <stdexcept>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_course/snapshot_json.hpp"

namespace uamc_course
{
namespace
{

std::string data_path(const std::string & name)
{
  return std::string(UAMC_COURSE_TEST_DATA_DIR) + "/" + name;
}

std::shared_ptr<const CourseSnapshot> practice_course()
{
  return CourseSnapshot::build(
    load_graphml_file(data_path("Competition_track_graph.graphml")),
    load_overlay_file(data_path("practice_intermediate_section_overlay.yaml")));
}

bool balanced(const std::string & json)
{
  int depth = 0;
  bool in_string = false;
  for (std::size_t i = 0; i < json.size(); ++i) {
    const char c = json[i];
    if (in_string) {
      if (c == '\\') {++i;} else if (c == '"') {in_string = false;}
    } else if (c == '"') {
      in_string = true;
    } else if (c == '{' || c == '[') {
      ++depth;
    } else if (c == '}' || c == ']') {
      if (--depth < 0) {return false;}
    }
  }
  return depth == 0 && !in_string;
}

TEST(SnapshotJson, WritesTheFinalTravelDirectionAndOverlayIds)
{
  const std::string json = snapshot_to_json(*practice_course());
  EXPECT_TRUE(balanced(json));
  EXPECT_NE(json.find("\"schema\":\"uamc.course_snapshot/1\""), std::string::npos);
  EXPECT_NE(json.find("\"traffic_side\":\"keep_left\""), std::string::npos);
  // Edge 1073 is 57 -> 51 in the file; keep-left reverses it, keeping the ID.
  EXPECT_NE(
    json.find("\"id\":1073,\"from\":\"51\",\"to\":\"57\",\"dotted\":false"), std::string::npos);
  EXPECT_NE(json.find("\"reversed\":true"), std::string::npos);
  EXPECT_NE(json.find("\"id\":\"tl_junction_to_54\""), std::string::npos);
  EXPECT_NE(json.find("\"id\":\"bay_s2\""), std::string::npos);
  EXPECT_NE(json.find("\"id\":\"start_junction\""), std::string::npos);
  EXPECT_NE(json.find("\"params\":{\"approach\":\"entry\"}"), std::string::npos);
}

TEST(SnapshotJson, EscapesStrings)
{
  Overlay overlay;
  overlay.id = "a\"b\\c\nd";
  overlay.revision = "1";
  overlay.source = "unit test";
  GraphData graph;
  graph.nodes = {{"1", 0.0, 0.0}, {"2", 1.0, 0.0}};
  Edge edge;
  edge.id = 1000;
  edge.from = "1";
  edge.to = "2";
  edge.length_m = 1.0;
  graph.edges = {edge};
  const std::string json = snapshot_to_json(*CourseSnapshot::build(graph, overlay));
  EXPECT_TRUE(balanced(json));
  EXPECT_NE(json.find("\"course_id\":\"a\\\"b\\\\c\\nd\""), std::string::npos);
}

TEST(SnapshotJson, PlannedRouteIsTheReferenceThePlannerDraws)
{
  const auto course = practice_course();
  const PlannedRoute route{"start_route", {"318", "333"}, "227"};
  const std::string json = snapshot_to_json(*course, route);
  EXPECT_TRUE(balanced(json));
  EXPECT_EQ(json.back(), '\n');
  // The plain snapshot is still in it, and the route sits beside it.
  EXPECT_NE(json.find("\"schema\":\"uamc.course_snapshot/1\""), std::string::npos);
  EXPECT_NE(json.find("\"planned_route\":{\"start\":\"start_route\",\"via\":[\"318\",\"333\"],"
      "\"to\":\"227\",\"length_m\":"), std::string::npos);
  std::vector<EdgeId> edges;
  const auto path = plan_route_reference(*course, "start_route", {"318", "333"}, "227", &edges);
  EXPECT_NE(json.find("\"edges\":[" + std::to_string(edges.front())), std::string::npos);
  // The last path point is the route's end: [x, y, yaw, s] with s the whole length.
  char tail[64];
  std::snprintf(tail, sizeof tail, ",%.17g]]", path->length());
  EXPECT_NE(json.find(tail), std::string::npos);
  // Thinned to the spacing, not every resampled point.
  const std::size_t points = std::count(json.begin(), json.end(), '[');
  EXPECT_LT(points, path->points().size());
  EXPECT_THROW(
    snapshot_to_json(*course, PlannedRoute{"no_such_start", {}, "227"}), std::runtime_error);
}

}  // namespace
}  // namespace uamc_course
