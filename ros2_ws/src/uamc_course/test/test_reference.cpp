#include <algorithm>
#include <cmath>
#include <iostream>
#include <map>
#include <memory>
#include <set>
#include <sstream>
#include <string>
#include <tuple>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/route.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{
namespace
{

constexpr double PI = 3.14159265358979323846;
constexpr double MIN_RADIUS = 0.411;

std::string data_path(const std::string & name)
{
  return std::string(UAMC_COURSE_TEST_DATA_DIR) + "/" + name;
}

Overlay overlay_for(TrafficSide side)
{
  Overlay overlay;
  overlay.id = "test";
  overlay.revision = "1";
  overlay.source = "unit test";
  overlay.traffic_side = side;
  return overlay;
}

std::shared_ptr<const CourseSnapshot> real_course(TrafficSide side)
{
  return CourseSnapshot::build(
    load_graphml_file(data_path("Competition_track_graph.graphml")), overlay_for(side));
}

struct TinyEdge
{
  std::string from;
  std::string to;
  std::string id;
  bool dotted;
};

// Nodes are (id, x, y); edges carry explicit ids and the dotted flag.
std::shared_ptr<const CourseSnapshot> tiny_course(
  const std::vector<std::pair<std::string, std::pair<double, double>>> & nodes,
  const std::vector<TinyEdge> & edges, Overlay overlay = overlay_for(TrafficSide::KeepRight))
{
  std::ostringstream xml;
  xml << "<?xml version='1.0'?>\n<graphml xmlns=\"http://graphml.graphdrawing.org/xmlns\">\n"
      << "<key id=\"d0\" for=\"node\" attr.name=\"x\" attr.type=\"double\"/>\n"
      << "<key id=\"d1\" for=\"node\" attr.name=\"y\" attr.type=\"double\"/>\n"
      << "<key id=\"d2\" for=\"edge\" attr.name=\"dotted\" attr.type=\"boolean\"/>\n"
      << "<graph edgedefault=\"directed\">\n";
  for (const auto & node : nodes) {
    xml << "<node id=\"" << node.first << "\"><data key=\"d0\">" << node.second.first
        << "</data><data key=\"d1\">" << node.second.second << "</data></node>\n";
  }
  for (const auto & edge : edges) {
    xml << "<edge source=\"" << edge.from << "\" target=\"" << edge.to << "\" id=\"" << edge.id
        << "\"><data key=\"d2\">" << (edge.dotted ? "true" : "false") << "</data></edge>\n";
  }
  xml << "</graph></graphml>\n";
  return CourseSnapshot::build(parse_graphml(xml.str(), "tiny"), std::move(overlay));
}

// A straight 1 m edge, a 90 degree left turn, a 1 m edge, a 90 degree right
// turn and a last edge. Edges: 1, 2, 3, 4.
std::shared_ptr<const CourseSnapshot> zigzag(Overlay overlay = overlay_for(TrafficSide::KeepRight))
{
  return tiny_course(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {1, 1}}, {"D", {2, 1}}, {"E", {3, 1}}},
    {{"A", "B", "1", false}, {"B", "C", "2", true}, {"C", "D", "3", false}, {"D", "E", "4", false}},
    std::move(overlay));
}

double max_abs_curvature(const ArcLengthPath & path)
{
  double worst = 0.0;
  for (const auto & p : path.points()) {worst = std::max(worst, std::fabs(p.curvature));}
  return worst;
}

TEST(ReferencePath, StraightRouteHasZeroCurvatureAndUniformSpacing)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1});
  ASSERT_TRUE(out.ok());
  const auto & pts = out.path->points();
  EXPECT_NEAR(out.path->length(), 1.0, 1e-9);
  EXPECT_EQ(pts.size(), 21u);  // every 5 cm, both ends
  EXPECT_NEAR(pts.front().x, 0.0, 1e-12);
  EXPECT_NEAR(pts.back().x, 1.0, 1e-12);
  for (const auto & p : pts) {
    EXPECT_NEAR(p.curvature, 0.0, 1e-12);
    EXPECT_NEAR(p.y, 0.0, 1e-12);
  }
}

TEST(ReferencePath, CornerIsRoundedToAnArcOfAtLeastTheMinimumRadius)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto & path = *out.path;
  EXPECT_LE(max_abs_curvature(path), 1.0 / MIN_RADIUS + 1e-9);
  EXPECT_GT(max_abs_curvature(path), 0.0);
  // The first corner turns left, the second right.
  EXPECT_GT(path.at(0.97).curvature, 0.0);
  EXPECT_LT(path.at(1.6).curvature, 0.0);
  // Ends are the drawn first and last node.
  EXPECT_NEAR(path.points().front().x, 0.0, 1e-9);
  EXPECT_NEAR(path.points().back().x, 3.0, 1e-9);
  EXPECT_NEAR(path.points().back().y, 1.0, 1e-9);
  // The path is G1: heading changes by about |kappa| * ds between neighbours.
  const auto & pts = path.points();
  for (std::size_t i = 1; i < pts.size(); ++i) {
    const double ds = pts[i].s - pts[i - 1].s;
    double dyaw = std::fmod(pts[i].yaw - pts[i - 1].yaw + 3 * PI, 2 * PI) - PI;
    EXPECT_LE(std::fabs(dyaw), (1.0 / MIN_RADIUS) * ds + 1e-9) << "at point " << i;
    // Position step equals the arc length step up to the chord error.
    EXPECT_NEAR(std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y), ds, 5e-4);
  }
}

TEST(ReferencePath, ArcLengthIsStrictlyIncreasingAndTotalMatchesTheSamples)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto & pts = out.path->points();
  EXPECT_EQ(pts.front().s, 0.0);
  for (std::size_t i = 1; i < pts.size(); ++i) {EXPECT_GT(pts[i].s, pts[i - 1].s);}
  // 2 m of straight line plus two quarter circles of radius 0.5 m.
  EXPECT_NEAR(out.path->length(), 2.0 + 2.0 * 0.5 * PI / 2.0, 1e-9);
}

TEST(ReferencePath, ArcLengthPathRejectsABadSequence)
{
  ReferencePoint a;
  ReferencePoint b;
  b.s = 0.0;  // not increasing
  EXPECT_THROW(ArcLengthPath({a, b}), std::invalid_argument);
  EXPECT_THROW(ArcLengthPath({a}), std::invalid_argument);
}

TEST(ReferencePath, RefusesATightCornerNamingTheMovementAndTheRadius)
{
  // Two 0.2 m edges meeting at a right angle: a 0.411 m radius needs 0.411 m
  // of tangent on each, the edges give 0.2 m at best.
  const auto course = tiny_course(
    {{"A", {0, 0}}, {"B", {0.2, 0}}, {"C", {0.2, 0.2}}},
    {{"A", "B", "7", false}, {"B", "C", "8", false}});
  const auto out = build_reference(*course, {7, 8});
  EXPECT_FALSE(out.ok());
  ASSERT_EQ(out.refusals.size(), 1u);
  const auto & r = out.refusals[0];
  EXPECT_EQ(r.code, "reference.radius_below_minimum");
  EXPECT_EQ(r.from_edge, 7);
  EXPECT_EQ(r.to_edge, 8);
  EXPECT_EQ(r.node, "B");
  EXPECT_NEAR(r.s_m, 0.2, 1e-9);
  EXPECT_NEAR(r.achieved_radius_m, 0.2, 1e-6);  // tan(45 deg) = 1, tangent 0.2 m
  EXPECT_DOUBLE_EQ(r.required_radius_m, MIN_RADIUS);
  EXPECT_NE(r.message.find("7 -> 8"), std::string::npos);
}

TEST(ReferencePath, ARelaxedMinimumRadiusAcceptsTheSameCorner)
{
  const auto course = tiny_course(
    {{"A", {0, 0}}, {"B", {0.2, 0}}, {"C", {0.2, 0.2}}},
    {{"A", "B", "7", false}, {"B", "C", "8", false}});
  ReferenceConfig config;
  config.min_radius_m = 0.15;
  const auto out = build_reference(*course, {7, 8}, config);
  ASSERT_TRUE(out.ok());
  EXPECT_LE(max_abs_curvature(*out.path), 1.0 / 0.15 + 1e-9);
}

TEST(ReferencePath, AUTurnIsRefusedNotDrawn)
{
  const auto course = tiny_course(
    {{"A", {0, 0}}, {"B", {1, 0}}}, {{"A", "B", "1", false}, {"B", "A", "2", false}});
  const auto out = build_reference(*course, {1, 2});
  ASSERT_FALSE(out.ok());
  EXPECT_EQ(out.refusals[0].code, "reference.radius_below_minimum");
  EXPECT_LT(out.refusals[0].achieved_radius_m, 0.01);
}

TEST(ReferencePath, IllegalEmptyAndBadConfigAreNamedRefusals)
{
  const auto course = zigzag();
  EXPECT_EQ(build_reference(*course, {}).refusals.at(0).code, "reference.empty_route");
  EXPECT_EQ(build_reference(*course, {1, 3}).refusals.at(0).code, "reference.route_illegal");
  EXPECT_EQ(build_reference(*course, {999}).refusals.at(0).code, "reference.route_illegal");
  ReferenceConfig config;
  config.spacing_m = 0.0;
  EXPECT_EQ(build_reference(*course, {1}, config).refusals.at(0).code, "reference.bad_config");
}

TEST(ReferencePath, AttributesFollowTheSourceEdge)
{
  Overlay overlay = overlay_for(TrafficSide::KeepRight);
  for (const auto & [id, edges, speed] : std::vector<std::tuple<std::string, std::vector<EdgeId>, std::string>>{
      {"slow", {2, 3}, "0.5"}, {"slower", {3}, "0.3"}})
  {
    Zone limit;
    limit.id = id;
    limit.kind = "speed";
    limit.edges = edges;
    limit.rules.push_back({"speed_limit", {{"speed_mps", speed}}});
    overlay.zones.push_back(limit);
  }
  Zone zone;
  zone.id = "zone";
  zone.kind = "speed";
  zone.edges = {4};
  zone.rules.push_back({"speed_limit", {{"speed_mps", "0.6"}}});
  overlay.zones.push_back(zone);
  const auto course = zigzag(std::move(overlay));
  const auto out = build_reference(*course, {1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  std::set<EdgeId> seen;
  for (const auto & p : out.path->points()) {
    seen.insert(p.edge);
    EXPECT_EQ(p.motion, Motion::Forward);
    EXPECT_EQ(p.dotted, p.edge == 2) << "edge " << p.edge;
    switch (p.edge) {
      case 1: EXPECT_FALSE(p.speed_hint_mps); break;
      case 2: ASSERT_TRUE(p.speed_hint_mps); EXPECT_DOUBLE_EQ(*p.speed_hint_mps, 0.5); break;
      case 3: ASSERT_TRUE(p.speed_hint_mps); EXPECT_DOUBLE_EQ(*p.speed_hint_mps, 0.3); break;
      case 4: ASSERT_TRUE(p.speed_hint_mps); EXPECT_DOUBLE_EQ(*p.speed_hint_mps, 0.6); break;
      default: FAIL() << "unexpected edge " << p.edge;
    }
  }
  EXPECT_EQ(seen, (std::set<EdgeId>{1, 2, 3, 4}));
  // Edges are met in route order, one span each, contiguous.
  const auto & spans = out.path->spans();
  ASSERT_EQ(spans.size(), 4u);
  for (std::size_t i = 0; i < 4; ++i) {
    EXPECT_EQ(spans[i].edge, static_cast<EdgeId>(i + 1));
    if (i > 0) {EXPECT_DOUBLE_EQ(spans[i].s_begin, spans[i - 1].s_end);}
  }
  EXPECT_DOUBLE_EQ(spans.back().s_end, out.path->length());
}

TEST(ArcLengthPath, EdgeOffsetAndSAgree)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto & path = *out.path;
  const auto passes = path.s_of_edge_offset(3, 0.1);
  ASSERT_EQ(passes.size(), 1U);
  const double s = passes[0];
  const auto back = path.edge_offset_of_s(s);
  ASSERT_TRUE(back);
  EXPECT_EQ(back->first, 3);
  EXPECT_NEAR(back->second, 0.1, 1e-9);
  EXPECT_TRUE(path.s_of_edge_offset(99, 0.0).empty());
}

TEST(ArcLengthPath, EveryPassOfARepeatedEdgeHasItsOwnS)
{
  // A square loop driven twice: a point 0.5 m along edge 2 is on the path twice, one lap apart.
  const auto course = tiny_course(
    {{"A", {0, 0}}, {"B", {2, 0}}, {"C", {2, 2}}, {"D", {0, 2}}},
    {{"A", "B", "1", false}, {"B", "C", "2", false}, {"C", "D", "3", false},
      {"D", "A", "4", false}});
  const auto out = build_reference(*course, {1, 2, 3, 4, 1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto passes = out.path->s_of_edge_offset(2, 0.5);
  ASSERT_EQ(passes.size(), 2U);
  EXPECT_LT(passes[0], passes[1]);
  EXPECT_NEAR(passes[1] - passes[0], 0.5 * out.path->length(), 0.3);  // a lap, give or take corner cuts
  // The nearest pass to where the car is says which lap a landmark belongs to.
  EXPECT_DOUBLE_EQ(nearest_pass(passes, passes[0] + 1.0), passes[0]);
  EXPECT_DOUBLE_EQ(nearest_pass(passes, passes[1] - 1.0), passes[1]);
  EXPECT_DOUBLE_EQ(nearest_pass({3.0}, 100.0), 3.0);
}

TEST(ArcLengthPath, ProjectionRoundTripsOnAndOffThePath)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto & path = *out.path;
  for (double s = 0.02; s < path.length() - 0.02; s += 0.037) {
    for (const double d : {-0.08, 0.0, 0.05}) {
      const auto ref = path.at(s);
      const double x = ref.x - std::sin(ref.yaw) * d;
      const double y = ref.y + std::cos(ref.yaw) * d;
      const auto proj = path.project(x, y);
      // The offset point is built on an interpolated normal, the projection
      // uses the chord: they differ by about kappa * ds / 2 * |d|.
      EXPECT_NEAR(proj.s, s, 6e-3) << "s=" << s << " d=" << d;
      EXPECT_NEAR(proj.d, d, 2e-3) << "s=" << s << " d=" << d;
      EXPECT_NEAR(std::remainder(proj.psi - ref.yaw, 2 * PI), 0.0, 1e-2);
      EXPECT_NEAR(proj.distance, std::fabs(d), 2e-3);
    }
  }
}

TEST(ArcLengthPath, ProjectionSignIsPositiveToTheLeft)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1});
  const auto left = out.path->project(0.5, 0.1);
  EXPECT_NEAR(left.d, 0.1, 1e-9);
  EXPECT_NEAR(left.s, 0.5, 1e-9);
  EXPECT_NEAR(out.path->project(0.5, -0.1).d, -0.1, 1e-9);
}

TEST(ArcLengthPath, WindowKeepsAProjectionOnTheRightPassOfALoop)
{
  // A square loop A-B-C-D-A driven twice; the same spot is on the path at s
  // and at s + loop length. The window decides which one.
  const auto course = tiny_course(
    {{"A", {0, 0}}, {"B", {2, 0}}, {"C", {2, 2}}, {"D", {0, 2}}},
    {{"A", "B", "1", false}, {"B", "C", "2", false}, {"C", "D", "3", false},
      {"D", "A", "4", false}});
  const auto out = build_reference(*course, {1, 2, 3, 4, 1, 2, 3, 4});
  ASSERT_TRUE(out.ok());
  const auto & path = *out.path;
  const auto & spans = path.spans();
  ASSERT_EQ(spans.size(), 8u);
  const double s1 = 0.5 * (spans[1].s_begin + spans[1].s_end);
  const double s2 = 0.5 * (spans[5].s_begin + spans[5].s_end);
  const auto probe = path.at(s1);
  const auto first = path.project(probe.x, probe.y, 0.0, spans[3].s_end);
  const auto second = path.project(probe.x, probe.y, spans[3].s_end, path.length());
  // The two passes sit on different sample grids, so the chords differ by
  // well under a millimetre of sag.
  EXPECT_NEAR(first.s, s1, 1e-6);
  EXPECT_NEAR(second.s, s2, 0.02);
  EXPECT_NEAR(first.d, 0.0, 1e-9);
  EXPECT_NEAR(second.d, 0.0, 1e-3);
}

TEST(ArcLengthPath, AtClampsAndInterpolates)
{
  const auto course = zigzag();
  const auto out = build_reference(*course, {1});
  const auto & path = *out.path;
  EXPECT_NEAR(path.at(-5.0).x, 0.0, 1e-12);
  EXPECT_NEAR(path.at(50.0).x, 1.0, 1e-12);
  EXPECT_NEAR(path.at(0.123).x, 0.123, 1e-12);
}

TEST(ReferencePath, KeepLeftPracticeOverlayCarriesSpeedHintsOnTheRoundabout)
{
  const auto course = CourseSnapshot::build(
    load_graphml_file(data_path("Competition_track_graph.graphml")),
    load_overlay_file(data_path("practice_intermediate_section_overlay.yaml")));
  // Plan along the ring edges the overlay hints (1362 ... 1372 are the ring).
  const auto & ring = course->zone_edges("z_ring_speed");
  ASSERT_FALSE(ring.empty());
  const auto out = build_reference(*course, {ring.front()});
  ASSERT_TRUE(out.ok());
  for (const auto & p : out.path->points()) {
    ASSERT_TRUE(p.speed_hint_mps);
    EXPECT_DOUBLE_EQ(*p.speed_hint_mps, 0.5);
  }
}

// A movement in context: one edge before and one after, so the neighbouring
// corners compete for the same edge lengths as on a real route.
std::vector<std::vector<EdgeId>> movement_routes(const CourseSnapshot & course)
{
  std::vector<std::vector<EdgeId>> routes;
  std::map<NodeId, std::vector<EdgeId>> into;
  std::map<NodeId, std::vector<EdgeId>> out_of;
  for (const auto & edge : course.edges()) {
    into[edge.to].push_back(edge.id);
    out_of[edge.from].push_back(edge.id);
  }
  for (const auto & [a, b] : all_movements(course)) {
    const auto * ea = course.find_edge(a);
    const auto * eb = course.find_edge(b);
    std::vector<EdgeId> before = into[ea->from];
    std::vector<EdgeId> after = out_of[eb->to];
    if (before.empty()) {before.push_back(0);}  // 0 = none
    if (after.empty()) {after.push_back(0);}
    for (const auto p : before) {
      for (const auto n : after) {
        std::vector<EdgeId> route;
        if (p != 0) {route.push_back(p);}
        route.push_back(a);
        route.push_back(b);
        if (n != 0) {route.push_back(n);}
        routes.push_back(route);
      }
    }
  }
  return routes;
}

void check_every_movement(TrafficSide side, const char * label)
{
  const auto course = real_course(side);
  const auto movements = all_movements(*course);
  ASSERT_FALSE(movements.empty());
  std::map<std::pair<EdgeId, EdgeId>, double> refused_movements;  // worst achieved radius
  std::size_t built = 0;
  std::size_t checked = 0;
  for (const auto & route : movement_routes(*course)) {
    if (!route_is_legal(*course, route)) {continue;}  // e.g. U-turn through itself
    ++checked;
    const auto out = build_reference(*course, route);
    if (out.ok()) {
      ++built;
      const auto & path = *out.path;
      ASSERT_LE(max_abs_curvature(path), 1.0 / MIN_RADIUS + 1e-9) << label;
      const auto & pts = path.points();
      for (std::size_t i = 1; i < pts.size(); ++i) {ASSERT_GT(pts[i].s, pts[i - 1].s);}
      for (const auto & p : pts) {
        ASSERT_NE(course->find_edge(p.edge), nullptr);
        ASSERT_EQ(p.dotted, course->find_edge(p.edge)->dotted);
      }
    } else {
      for (const auto & r : out.refusals) {
        ASSERT_EQ(r.code, "reference.radius_below_minimum") << label;
        ASSERT_NE(course->find_edge(r.from_edge), nullptr);
        ASSERT_NE(course->find_edge(r.to_edge), nullptr);
        ASSERT_FALSE(r.node.empty());
        ASSERT_LT(r.achieved_radius_m, MIN_RADIUS);
        ASSERT_GE(r.achieved_radius_m, 0.0);
        ASSERT_EQ(course->find_edge(r.from_edge)->to, r.node);
        const auto key = std::make_pair(r.from_edge, r.to_edge);
        const auto found = refused_movements.find(key);
        if (found == refused_movements.end() || r.achieved_radius_m < found->second) {
          refused_movements[key] = r.achieved_radius_m;
        }
      }
    }
  }
  EXPECT_GT(checked, movements.size());
  EXPECT_GT(built, 0u);
  // Findings about the course geometry: printed so the log can list them.
  std::cout << "[ref] " << label << ": " << movements.size() << " movements, " << checked
            << " movement-in-context routes, " << built << " built, "
            << refused_movements.size() << " movements refused\n";
  for (const auto & [movement, radius] : refused_movements) {
    const auto * ea = course->find_edge(movement.first);
    std::cout << "[ref]   refused " << movement.first << " -> " << movement.second << " at node "
              << ea->to << ", achieved radius " << radius << " m\n";
  }
}

TEST(ReferencePathRealGraph, EveryMovementKeepRightIsDrivableOrANamedRefusal)
{
  check_every_movement(TrafficSide::KeepRight, "keep_right");
}

TEST(ReferencePathRealGraph, EveryMovementKeepLeftIsDrivableOrANamedRefusal)
{
  check_every_movement(TrafficSide::KeepLeft, "keep_left");
}

TEST(ReferencePathRealGraph, ARoutePlannedByDijkstraBuildsOrRefusesByName)
{
  const auto course = real_course(TrafficSide::KeepRight);
  DijkstraRouteProvider provider;
  RouteRequest request;
  request.from = "1";
  request.to = "300";
  const auto planned = provider.plan(*course, request);
  ASSERT_TRUE(planned.ok()) << planned.detail;
  const auto out = build_reference(*course, planned.route.edges);
  if (out.ok()) {
    EXPECT_LE(max_abs_curvature(*out.path), 1.0 / MIN_RADIUS + 1e-9);
    EXPECT_NEAR(out.path->length(), planned.route.cost_m, 0.1 * planned.route.cost_m);
  } else {
    for (const auto & r : out.refusals) {EXPECT_FALSE(r.message.empty());}
  }
}

// The bus lane is never driven (T12): the planner treats every edge of a bus_only zone as closed, so
// a route is planned around it, and a task whose only route needs one is refused, not driven.
std::shared_ptr<const CourseSnapshot> bus_lane_course(const std::vector<EdgeId> & bus_edges)
{
  Overlay overlay = overlay_for(TrafficSide::KeepRight);
  overlay.starts.push_back({"start", "A", 0.0, 0.0, 0.0});
  Zone zone;
  zone.id = "z_bus";
  zone.kind = "bus_lane";
  zone.edges = bus_edges;
  zone.rules.push_back({"lane_use", {{"allowed", "bus_only"}, {"penalty", "infraction"}}});
  overlay.zones.push_back(zone);
  // A straight way A-B-C (edges 1, 2) and a detour A-D-E-C (edges 3, 4, 5).
  return tiny_course(
    {{"A", {0, 0}}, {"B", {2, 0}}, {"C", {4, 0}}, {"D", {0, 2}}, {"E", {4, 2}}},
    {{"A", "B", "1", false}, {"B", "C", "2", false}, {"A", "D", "3", false}, {"D", "E", "4", false},
      {"E", "C", "5", false}},
    std::move(overlay));
}

TEST(BusLane, TheSnapshotListsTheEdgesOfEveryBusOnlyZone)
{
  EXPECT_EQ(bus_lane_course({2})->bus_only_edges(), (std::vector<EdgeId>{2}));
  // A bus lane zone whose rule does not say bus_only (a different lane_use) blocks nothing.
  Overlay overlay = overlay_for(TrafficSide::KeepRight);
  Zone zone;
  zone.id = "z_other";
  zone.kind = "bus_lane";
  zone.edges = {2};
  zone.rules.push_back({"lane_use", {{"penalty", "infraction"}}});
  overlay.zones.push_back(zone);
  EXPECT_TRUE(tiny_course({{"A", {0, 0}}, {"B", {2, 0}}, {"C", {4, 0}}},
    {{"A", "B", "1", false}, {"B", "C", "2", false}}, overlay)->bus_only_edges().empty());
}

TEST(BusLane, ThePlannerRoutesAroundABusOnlyEdge)
{
  std::vector<EdgeId> edges;
  plan_route_reference(*bus_lane_course({2}), "start", {}, "C", ReferenceConfig{}, &edges);
  EXPECT_EQ(edges, (std::vector<EdgeId>{3, 4, 5}));
}

TEST(BusLane, ATaskWhoseOnlyRouteNeedsABusOnlyEdgeIsRefused)
{
  // Edge 1 leads the straight way and the detour starts at A as well; closing 1 and 3 leaves none.
  EXPECT_THROW(
    plan_route_reference(*bus_lane_course({1, 3}), "start", {}, "C", ReferenceConfig{}),
    std::runtime_error);
}

TEST(BusLane, ThePracticeOverlaysRedLaneEdgeIsNeverPlanned)
{
  const auto course = CourseSnapshot::build(
    load_graphml_file(data_path("Competition_track_graph.graphml")),
    load_overlay_file(data_path("practice_intermediate_section_overlay.yaml")));
  EXPECT_EQ(course->bus_only_edges(), (std::vector<EdgeId>{1068}));
  // Edge 1068 is the only way into node 50: the route provider alone finds it, planning refuses it.
  EXPECT_TRUE(DijkstraRouteProvider().plan(*course, {"51", "50", {}, {}}).ok());
  EXPECT_THROW(
    plan_route_reference(*course, "start_junction", {}, "50", ReferenceConfig{}), std::runtime_error);
}

}  // namespace
}  // namespace uamc_course
