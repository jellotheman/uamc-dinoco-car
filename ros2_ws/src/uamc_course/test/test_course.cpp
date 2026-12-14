#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <memory>
#include <optional>
#include <set>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/error.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/route.hpp"
#include "uamc_course/sha256.hpp"
#include "uamc_course/snapshot.hpp"

namespace uamc_course
{
namespace
{

const char * const TECHFEST_SHA256 =
  "4e946838644cece6fc993d156f610e38781b2a67100573b6e21ff7cc62dc4117";
constexpr double PI = 3.14159265358979323846;

std::string data_path(const std::string & name)
{
  return std::string(UAMC_COURSE_TEST_DATA_DIR) + "/" + name;
}

std::string read_text(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  std::ostringstream text;
  text << in.rdbuf();
  return text.str();
}

GraphData real_graph() {return load_graphml_file(data_path("Competition_track_graph.graphml"));}

Overlay minimal_overlay(TrafficSide side)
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
  return CourseSnapshot::build(real_graph(), minimal_overlay(side));
}

std::shared_ptr<const CourseSnapshot> practice_course()
{
  return CourseSnapshot::build(
    real_graph(), load_overlay_file(data_path("practice_intermediate_section_overlay.yaml")));
}

// Small GraphML with one string key per attribute used. Edge tuple: source,
// target, id ("" for none).
struct TinyEdge
{
  std::string from;
  std::string to;
  std::string id;
};

std::string tiny_graphml(
  const std::vector<std::pair<std::string, std::pair<double, double>>> & nodes,
  const std::vector<TinyEdge> & edges)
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
    xml << "<edge source=\"" << edge.from << "\" target=\"" << edge.to << "\"";
    if (!edge.id.empty()) {xml << " id=\"" << edge.id << "\"";}
    xml << "><data key=\"d2\">false</data></edge>\n";
  }
  xml << "</graph></graphml>\n";
  return xml.str();
}

// A -> B -> D (length 2) and A -> C -> D (length 4); ids are explicit.
std::shared_ptr<const CourseSnapshot> diamond()
{
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {0, 2}}, {"D", {2, 0}}},
    {{"A", "B", "1"}, {"B", "D", "2"}, {"A", "C", "3"}, {"C", "D", "4"}});
  return CourseSnapshot::build(parse_graphml(xml, "diamond"), minimal_overlay(TrafficSide::KeepRight));
}

std::vector<Issue> issues_of_build(GraphData graph, const Overlay & overlay)
{
  try {
    CourseSnapshot::build(std::move(graph), overlay);
  } catch (const CourseError & error) {
    return error.issues();
  }
  return {};
}

bool has_code(const std::vector<Issue> & issues, const std::string & code)
{
  return std::any_of(
    issues.begin(), issues.end(), [&](const Issue & issue) {return issue.code == code;});
}

Overlay overlay_from(const std::string & body)
{
  return parse_overlay("course: {id: t, revision: '1', source: test, traffic_side: keep_right}\n" +
           body, "inline");
}

// ---------------------------------------------------------------- load

TEST(Sha256, MatchesKnownVector)
{
  EXPECT_EQ(
    sha256_hex("abc"), "ba7816bf8f01cfea414140de5dae2223b00361a396177a9cb410ff61f20015ad");
  EXPECT_EQ(
    sha256_hex(""), "e3b0c44298fc1c149afbf4c8996fb92427ae41e4649b934ca495991b7852b855");
}

TEST(Graph, LoadsTechFestGraphAndRecordsChecksum)
{
  const auto graph = real_graph();
  EXPECT_EQ(graph.nodes.size(), 505U);
  EXPECT_EQ(graph.edges.size(), 556U);
  EXPECT_EQ(graph.sha256, TECHFEST_SHA256);
  const auto dotted = std::count_if(
    graph.edges.begin(), graph.edges.end(), [](const Edge & edge) {return edge.dotted;});
  EXPECT_EQ(dotted, 167);
}

TEST(Graph, EdgeIdsAreStableFileOrderIds)
{
  const auto graph = real_graph();
  EXPECT_EQ(graph.edges.front().id, kAutoEdgeIdBase);
  EXPECT_EQ(graph.edges.back().id, kAutoEdgeIdBase + 555);
  const auto course = real_course(TrafficSide::KeepRight);
  const Edge * edge = course->find_edge(1068);
  ASSERT_NE(edge, nullptr);
  EXPECT_EQ(edge->from, "50");
  EXPECT_EQ(edge->to, "57");
}

TEST(Graph, CoLocatedNodesStayDistinct)
{
  const auto course = real_course(TrafficSide::KeepRight);
  const Node * a = course->find_node("57");
  const Node * b = course->find_node("58");
  ASSERT_NE(a, nullptr);
  ASSERT_NE(b, nullptr);
  EXPECT_DOUBLE_EQ(a->x, b->x);
  EXPECT_DOUBLE_EQ(a->y, b->y);
  EXPECT_NE(course->node_index("57"), course->node_index("58"));
  std::set<std::pair<double, double>> positions;
  for (const auto & node : course->nodes()) {positions.insert({node.x, node.y});}
  EXPECT_EQ(course->nodes().size(), 505U);
  EXPECT_EQ(positions.size(), 480U);
}

// ---------------------------------------------------- graph validation

TEST(GraphValidation, RejectsDuplicateEdgeIds)
{
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {2, 0}}}, {{"A", "B", "7"}, {"B", "C", "7"}});
  try {
    parse_graphml(xml, "dup");
    FAIL() << "duplicate edge id was accepted";
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.edge_duplicate_id"));
  }
}

TEST(GraphValidation, RejectsEdgeIdsOutsideUint16Range)
{
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}}, {{"A", "B", "70000"}, {"B", "A", "-3"}, {"B", "A", "x"}});
  try {
    parse_graphml(xml, "range");
    FAIL() << "out-of-range ids were accepted";
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.edge_id"));
    EXPECT_EQ(error.issues().size(), 3U);  // all listed, not only the first
  }
}

TEST(GraphValidation, AutoIdsMustStayInRange)
{
  std::vector<std::pair<std::string, std::pair<double, double>>> nodes{{"A", {0, 0}}, {"B", {1, 0}}};
  std::vector<TinyEdge> edges(kMaxEdgeId - kAutoEdgeIdBase + 2, TinyEdge{"A", "B", ""});
  try {
    parse_graphml(tiny_graphml(nodes, edges), "many");
    FAIL() << "auto ids past the limit were accepted";
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.edge_id"));
  }
}

TEST(GraphValidation, ListsEveryStructuralProblem)
{
  const std::string xml =
    "<graphml xmlns=\"http://graphml.graphdrawing.org/xmlns\">"
    "<key id=\"d0\" for=\"node\" attr.name=\"x\" attr.type=\"double\"/>"
    "<key id=\"d1\" for=\"node\" attr.name=\"y\" attr.type=\"double\"/>"
    "<graph><node id=\"A\"><data key=\"d0\">0</data><data key=\"d1\">0</data></node>"
    "<node id=\"A\"><data key=\"d0\">1</data><data key=\"d1\">0</data></node>"
    "<node id=\"B\"><data key=\"d0\">abc</data><data key=\"d1\">0</data></node>"
    "<node id=\"C\"><data key=\"d0\">1</data></node>"
    "<edge source=\"A\" target=\"Z\"/></graph></graphml>";
  try {
    parse_graphml(xml, "bad");
    FAIL() << "bad graph was accepted";
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.node_duplicate"));
    EXPECT_TRUE(error.has_code("graph.node_coordinate"));
    EXPECT_TRUE(error.has_code("graph.edge_endpoint"));
    EXPECT_GE(error.issues().size(), 4U);
  }
}

TEST(GraphValidation, RejectsMalformedXmlAndMissingFile)
{
  try {
    parse_graphml("<graphml><graph>", "broken");
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.xml"));
  }
  try {
    load_graphml_file(data_path("does_not_exist.graphml"));
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("graph.unreadable"));
  }
}

// ------------------------------------------------------------- routes

TEST(Route, LegalRouteFollowsDirectedEdges)
{
  const auto course = real_course(TrafficSide::KeepRight);
  const auto outcome = DijkstraRouteProvider().plan(*course, {"50", "51", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1068, 1073}));
  EXPECT_TRUE(route_is_legal(*course, outcome.route.edges));
  double length = 0.0;
  for (const EdgeId id : outcome.route.edges) {length += course->find_edge(id)->length_m;}
  EXPECT_NEAR(outcome.route.cost_m, length, 1e-9);
}

TEST(Route, JunctionUTurnBetweenCoLocatedNodesIsImpossible)
{
  const auto course = real_course(TrafficSide::KeepRight);
  const auto outcome = DijkstraRouteProvider().plan(*course, {"57", "58", {}, {}});
  EXPECT_EQ(outcome.status, RouteStatus::NoRoute);
  EXPECT_TRUE(outcome.route.edges.empty());
  // Joining edges that merely share a position is not a legal route.
  EXPECT_FALSE(route_is_legal(*course, {1068, 1075}));  // 50->57 then 58->55
  EXPECT_FALSE(route_is_legal(*course, {1068, 99999}));
}

TEST(Route, EveryPlannedRouteIsConnectedOnTheRealGraph)
{
  const auto course = real_course(TrafficSide::KeepRight);
  const DijkstraRouteProvider provider;
  int planned = 0;
  for (std::size_t i = 0; i < course->nodes().size(); i += 37) {
    for (std::size_t j = 5; j < course->nodes().size(); j += 41) {
      const auto outcome = provider.plan(*course, {course->nodes()[i].id, course->nodes()[j].id, {}, {}});
      if (outcome.ok()) {
        ++planned;
        EXPECT_TRUE(route_is_legal(*course, outcome.route.edges));
      }
    }
  }
  EXPECT_GT(planned, 50);
}

TEST(Route, RoundaboutRouteKeepRight)
{
  const auto course = real_course(TrafficSide::KeepRight);
  const DijkstraRouteProvider provider;
  auto outcome = provider.plan(*course, {"332", "342", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1361, 1362, 1364, 1366}));  // 332-333-334-335-342
  // The open ring has no shortcut: 341 -> 333 goes round via 331 and 332.
  outcome = provider.plan(*course, {"341", "333", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1373, 1360, 1361}));
}

TEST(Route, ViaNodesAreVisitedInOrder)
{
  const auto course = diamond();
  const auto outcome = DijkstraRouteProvider().plan(*course, {"A", "D", {"C"}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{3, 4}));
}

TEST(Route, BlockedEdgeForcesDetourAndRestores)
{
  const auto course = diamond();
  const DijkstraRouteProvider provider;
  auto outcome = provider.plan(*course, {"A", "D", {}, {}});
  ASSERT_TRUE(outcome.ok());
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1, 2}));
  const double short_cost = outcome.route.cost_m;

  outcome = provider.plan(*course, {"A", "D", {}, {1}});
  ASSERT_TRUE(outcome.ok());
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{3, 4}));
  EXPECT_GT(outcome.route.cost_m, short_cost);

  outcome = provider.plan(*course, {"A", "D", {}, {1, 3}});
  EXPECT_EQ(outcome.status, RouteStatus::NoRoute);

  outcome = provider.plan(*course, {"A", "D", {}, {42}});
  EXPECT_EQ(outcome.status, RouteStatus::UnknownBlockedEdge);

  EXPECT_FALSE(route_is_legal(*course, {1, 2}, {2}));
}

TEST(Route, UnknownNodesAreRefused)
{
  const auto course = diamond();
  EXPECT_EQ(
    DijkstraRouteProvider().plan(*course, {"A", "nowhere", {}, {}}).status,
    RouteStatus::UnknownNode);
  EXPECT_EQ(
    DijkstraRouteProvider().plan(*course, {"A", "D", {"nowhere"}, {}}).status,
    RouteStatus::UnknownNode);
}

// -------------------------------------------------------- traffic side

TEST(TrafficSide, KeepLeftReversesEveryEdgeAndKeepsIds)
{
  const auto right = real_course(TrafficSide::KeepRight);
  const auto left = real_course(TrafficSide::KeepLeft);
  ASSERT_EQ(left->edges().size(), right->edges().size());
  for (std::size_t i = 0; i < right->edges().size(); ++i) {
    const Edge & r = right->edges()[i];
    const Edge & l = left->edges()[i];
    EXPECT_EQ(l.id, r.id);
    EXPECT_EQ(l.from, r.to);
    EXPECT_EQ(l.to, r.from);
    EXPECT_TRUE(l.reversed);
    EXPECT_FALSE(r.reversed);
    EXPECT_DOUBLE_EQ(l.length_m, r.length_m);
    EXPECT_EQ(l.dotted, r.dotted);
  }
  EXPECT_EQ(left->traffic_side(), TrafficSide::KeepLeft);
  EXPECT_EQ(left->graph_sha256(), TECHFEST_SHA256);
}

TEST(TrafficSide, KeepLeftRoutesAreTheReversedKeepRightRoutes)
{
  const auto left = real_course(TrafficSide::KeepLeft);
  const DijkstraRouteProvider provider;
  auto outcome = provider.plan(*left, {"51", "50", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1073, 1068}));
  // The roundabout turns clockwise: 342 -> 335 -> 334 -> 367.
  outcome = provider.plan(*left, {"342", "367", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{1366, 1364, 1400}));
  // The junction U-turn is impossible in this side too.
  EXPECT_EQ(provider.plan(*left, {"58", "57", {}, {}}).status, RouteStatus::NoRoute);
  const Edge * ring = left->find_edge(1364);
  ASSERT_NE(ring, nullptr);
  EXPECT_EQ(ring->from, "335");
  EXPECT_EQ(ring->to, "334");
}

// ------------------------------------------------------------- overlay

TEST(Overlay, PracticeSectionLoadsAndResolves)
{
  const auto course = practice_course();
  EXPECT_EQ(course->course_id(), "practice-intermediate-section");
  EXPECT_EQ(course->revision(), "r2");
  EXPECT_EQ(course->traffic_side(), TrafficSide::KeepLeft);
  EXPECT_EQ(course->overlay_sha256().size(), 64U);
  const Overlay & overlay = course->overlay();
  EXPECT_EQ(overlay.stop_lines.size(), 5U);  // junction, ring entries 342 and 318, and the two mirrored stop lines
  EXPECT_EQ(overlay.signals.size(), 1U);
  EXPECT_EQ(overlay.signals[0].movements.size(), 3U);
  EXPECT_EQ(overlay.roundabouts.size(), 1U);
  EXPECT_EQ(overlay.roundabouts[0].entries.size(), 3U);
  EXPECT_EQ(overlay.roundabouts[0].entries[0].zone, "");             // rb1_entry_342
  EXPECT_EQ(overlay.roundabouts[0].entries[1].zone, "");             // rb1_entry_398
  EXPECT_EQ(overlay.roundabouts[0].entries[2].zone, "z_rb1_ring");   // rb1_entry_318
  EXPECT_EQ(overlay.parking_bays.size(), 3U);  // bay_s2 is the parking task's, between bay_s1 and bay_s3
  EXPECT_EQ(overlay.parking_bays[1].entry, "reverse");
  ASSERT_EQ(overlay.zones.size(), 15U);  // Includes the bottom-road practice speed zone (B9b).
  const auto find_zone = [&](const std::string & id) {
      return std::find_if(overlay.zones.begin(), overlay.zones.end(),
        [&](const auto & zone) {return zone.id == id;});
    };
  const auto junction = find_zone("z_junction_north_exit");
  ASSERT_NE(junction, overlay.zones.end());
  EXPECT_EQ(junction->kind, "junction_exit");
  EXPECT_EQ(junction->edges, (std::vector<EdgeId>{1072}));
  const auto bus = find_zone("z_bus_lane");
  ASSERT_NE(bus, overlay.zones.end());
  EXPECT_EQ(bus->kind, "bus_lane");
  EXPECT_EQ(bus->rules.at(0).params.at("allowed"), "bus_only");
  EXPECT_EQ(bus->polygon.size(), 4U);  // the red band of the organiser's drawing (see the overlay)
  const auto fog = find_zone("z_fog_example");
  ASSERT_NE(fog, overlay.zones.end());
  EXPECT_EQ(fog->polygon.size(), 4U);
  for (const auto & crosswalk : overlay.crosswalks) {
    const auto zone = find_zone(crosswalk.zone);
    ASSERT_NE(zone, overlay.zones.end()) << crosswalk.id;
    EXPECT_EQ(zone->kind, "crosswalk");
  }
  EXPECT_TRUE(course->active_closed_edges().empty());
}

TEST(Overlay, StartPosesAreResolvedFromNodeAndOffset)
{
  const auto course = practice_course();
  const StartPose * explicit_yaw = course->find_start("start_junction");
  ASSERT_NE(explicit_yaw, nullptr);
  EXPECT_EQ(explicit_yaw->node, "51");
  EXPECT_NEAR(explicit_yaw->x, 15.29, 1e-9);
  EXPECT_NEAR(explicit_yaw->yaw_rad, 1.5708, 1e-9);
  // Node 224 has one outgoing edge after reversal (224 -> 223, heading west).
  const StartPose * derived = course->find_start("start_bottom");
  ASSERT_NE(derived, nullptr);
  EXPECT_NEAR(std::abs(derived->yaw_rad), PI, 0.05);  // west, road is not exactly level
  EXPECT_NEAR(derived->x, 7.41, 1e-9);
}

TEST(Overlay, LandmarksAreOnTheLaneCentreFacingTheDirectionOfTravel)
{
  const auto course = practice_course();
  // Stop lines, crosswalks, signs and bays, in that order.
  EXPECT_EQ(course->landmarks().size(), 5U + 3U + 9U + 3U);
  const Landmark * line = course->find_landmark("sl_junction_south");
  ASSERT_NE(line, nullptr);
  EXPECT_EQ(line->kind, LandmarkKind::StopLine);
  EXPECT_EQ(line->edge, 1069);
  EXPECT_DOUBLE_EQ(line->offset_m, 0.26);
  const Edge * edge = course->find_edge(1069);
  const Node * from = course->find_node(edge->from);
  const Node * to = course->find_node(edge->to);
  const double length = std::hypot(to->x - from->x, to->y - from->y);
  EXPECT_NEAR(line->x, from->x + (to->x - from->x) / length * 0.26, 1e-12);
  EXPECT_NEAR(line->y, from->y + (to->y - from->y) / length * 0.26, 1e-12);
  EXPECT_NEAR(line->yaw_rad, std::atan2(to->y - from->y, to->x - from->x), 1e-12);
  EXPECT_EQ(course->find_landmark("cw_junction_south")->kind, LandmarkKind::Crosswalk);
  EXPECT_EQ(course->find_landmark("sign_parking_bays")->kind, LandmarkKind::Sign);
  EXPECT_EQ(course->find_landmark("rb1"), nullptr);  // a roundabout is not a landmark
  // A bay keeps its own pose; its offset is the bay centre projected onto its edge.
  const Landmark * bay = course->find_landmark("bay_s2");
  ASSERT_NE(bay, nullptr);
  EXPECT_EQ(bay->kind, LandmarkKind::ParkingBay);
  EXPECT_DOUBLE_EQ(bay->x, 10.19);
  EXPECT_DOUBLE_EQ(bay->yaw_rad, 3.1416);
  EXPECT_GT(bay->offset_m, 0.0);
  EXPECT_LT(bay->offset_m, course->find_edge(1259)->length_m);
}

TEST(Overlay, TheJunctionAndTheRoundaboutAreFoundInTheGraph)
{
  const auto course = practice_course();
  // The junction near 57-60 (co-located nodes about 15.48, 3.83).
  bool found = false;
  for (const auto & junction : course->junctions()) {
    EXPECT_GE(junction.nodes.size(), 3U);
    if (std::hypot(junction.x - 15.48, junction.y - 3.83) < 0.1) {
      found = true;
      EXPECT_NE(std::find(junction.nodes.begin(), junction.nodes.end(), "57"), junction.nodes.end());
    }
  }
  EXPECT_TRUE(found);
  // The ring's nodes lie on a circle: the fit has a small residual and the nodes sit at its radius.
  ASSERT_EQ(course->roundabout_geometry().size(), 1U);
  const auto & ring = course->roundabout_geometry()[0];
  EXPECT_EQ(ring.id, "rb1");
  EXPECT_GT(ring.radius_m, 0.5);
  EXPECT_LT(ring.radius_m, 2.0);
  for (const EdgeId id : course->overlay().roundabouts[0].ring_edges) {
    const Node * node = course->find_node(course->find_edge(id)->from);
    EXPECT_NEAR(std::hypot(node->x - ring.x, node->y - ring.y), ring.radius_m, 0.05);
  }
}

TEST(Overlay, RouteStartFacesNorthUpTheJunctionApproach)
{
  // T6b: the connected Intermediate route starts 1.5 m before the junction's stop line.
  const auto course = practice_course();
  const StartPose * start = course->find_start("start_route");
  ASSERT_NE(start, nullptr);
  EXPECT_EQ(start->node, "261");
  EXPECT_NEAR(start->yaw_rad, PI / 2.0, 0.05);
}

TEST(Overlay, RouteOverPracticeSectionUsesOverlayEdges)
{
  const auto course = practice_course();
  const auto outcome = DijkstraRouteProvider().plan(*course, {"51", "50", {}, {}});
  ASSERT_TRUE(outcome.ok()) << outcome.detail;
  const auto & movement = course->overlay().signals[0].movements[0];
  EXPECT_EQ(outcome.route.edges, (std::vector<EdgeId>{movement.from_edge, movement.to_edge}));
}

TEST(OverlayValidation, ClosuresFeedThePlanner)
{
  const auto overlay = overlay_from(
    "closures:\n  - {id: c1, edges: [3], active: true, reason: test}\n"
    "  - {id: c2, edges: [4], active: false}\n");
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {0, 2}}, {"D", {2, 0}}},
    {{"A", "B", "1"}, {"B", "D", "2"}, {"A", "C", "3"}, {"C", "D", "4"}});
  const auto course = CourseSnapshot::build(parse_graphml(xml, "d"), overlay);
  EXPECT_EQ(course->active_closed_edges(), (std::vector<EdgeId>{3}));
}

// A speed limit and a closure each have one encoding (T8f-a): a zone `speed_limit` rule and a
// `closures` entry. A malformed or empty speed zone is an error, never a missing limit.
std::shared_ptr<const CourseSnapshot> square_course(const std::string & zones)
{
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {1, 1}}, {"D", {5, 5}}},
    {{"A", "B", "1"}, {"B", "C", "2"}, {"C", "D", "3"}});
  return CourseSnapshot::build(parse_graphml(xml, "d"), overlay_from(zones));
}

TEST(OverlayValidation, UnknownRulesAreRejectedEvenAlongsideValidRulesAndOffRoute)
{
  for (const auto & rules : {"[{type: speed_limt}]",
      "[{type: conflict_area}, {type: speed_limt}]"}) {
    try {
      square_course(std::string("zones:\n  - {id: unused, kind: k, edges: [3], rules: ") + rules + "}\n");
      FAIL() << "unknown rule accepted";
    } catch (const CourseError & error) {
      EXPECT_TRUE(error.has_code("overlay.unknown_rule"));
      EXPECT_NE(std::string(error.what()).find("unused"), std::string::npos);
      EXPECT_NE(std::string(error.what()).find("speed_limt"), std::string::npos);
    }
  }
}

TEST(OverlayValidation, APolygonOnlySpeedZoneLimitsTheEdgesInsideIt)
{
  // Edge 1's midpoint (0.5, 0) and edge 2's (1, 0.5) are inside; edge 3's (3, 3) is not.
  const auto course = square_course(
    "zones:\n  - id: z\n    kind: speed\n    polygon: [[-0.2, -0.2], [1.2, -0.2], [1.2, 1.2], [-0.2, 1.2]]\n"
    "    rules:\n      - {type: speed_limit, params: {speed_mps: \"0.3\"}}\n");
  EXPECT_EQ(course->zone_edges("z"), (std::vector<EdgeId>{1, 2}));
  EXPECT_EQ(course->speed_limits(), (std::map<EdgeId, double>{{1, 0.3}, {2, 0.3}}));
}

TEST(OverlayValidation, OverlappingSpeedZonesKeepTheLowestLimit)
{
  const auto course = square_course(
    "zones:\n  - {id: a, kind: speed, edges: [1, 2], rules: [{type: speed_limit, params: {speed_mps: \"0.5\"}}]}\n"
    "  - {id: b, kind: speed, edges: [2], rules: [{type: speed_limit, params: {speed_mps: \"0.2\"}}]}\n");
  EXPECT_EQ(course->speed_limits(), (std::map<EdgeId, double>{{1, 0.5}, {2, 0.2}}));
}

TEST(OverlayValidation, AMalformedOrEmptySpeedZoneIsRefused)
{
  for (const std::string speed : {"fast", "0", "-1", "0.3m", "nan", ""}) {
    try {
      square_course(
        "zones:\n  - {id: z, kind: speed, edges: [1], rules: [{type: speed_limit, params: {speed_mps: \"" +
        speed + "\"}}]}\n");
      FAIL() << "speed_mps '" << speed << "' was accepted";
    } catch (const CourseError & error) {
      EXPECT_TRUE(error.has_code("overlay.value")) << speed;
    }
  }
  EXPECT_THROW(
    square_course("zones:\n  - {id: z, kind: speed, edges: [1], rules: [{type: speed_limit}]}\n"),
    CourseError);
  // A polygon that contains no edge midpoint gives no limit, which is an error.
  EXPECT_THROW(
    square_course(
      "zones:\n  - id: z\n    kind: speed\n    polygon: [[10, 10], [11, 10], [11, 11]]\n"
      "    rules:\n      - {type: speed_limit, params: {speed_mps: \"0.3\"}}\n"),
    CourseError);
}

TEST(OverlayValidation, TheOldSpeedHintsListAndAClosedZoneRuleAreRefused)
{
  EXPECT_THROW(
    square_course("speed_hints:\n  - {id: sh, edges: [1], speed_mps: 0.5}\n"), CourseError);
  try {
    square_course(
      "zones:\n  - {id: z, kind: bus_lane, edges: [1], rules: [{type: lane_use, params: {penalty: closed}}]}\n");
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.value"));
  }
}

// A stop line's rule has one encoding: its `kind` (stop, yield or signal). Everything else that
// speaks about the rule must agree with it, and a contradiction is a build error (T8f-b).
std::vector<Issue> rule_issues(const std::string & body)
{
  const auto xml = tiny_graphml(
    {{"A", {0, 0}}, {"B", {1, 0}}, {"C", {1, 1}}, {"D", {5, 5}}},
    {{"A", "B", "1"}, {"B", "C", "2"}, {"C", "D", "3"}});
  return issues_of_build(parse_graphml(xml, "d"), overlay_from(body));
}

const char * const LINES =
  "stop_lines:\n  - {id: sl_stop, edge: 1, offset_m: 0.5, kind: stop}\n"
  "  - {id: sl_yield, edge: 2, offset_m: 0.5, kind: yield}\n"
  "  - {id: sl_signal, edge: 3, offset_m: 0.5, kind: signal}\n";

TEST(OverlayRules, ARoundaboutEntryMayNameItsOwnZone)
{
  const auto overlay = overlay_from(
    "zones:\n  - {id: z, kind: roundabout_ring, polygon: [[0, 0], [1, 0], [1, 1]]}\n"
    "roundabouts:\n  - {id: rb, ring_edges: [1362], entries: [{id: en, edge: 1366, zone: z}, {id: en2, edge: 1370}]}\n");
  ASSERT_EQ(overlay.roundabouts.size(), 1U);
  EXPECT_EQ(overlay.roundabouts[0].entries[0].zone, "z");
  EXPECT_EQ(overlay.roundabouts[0].entries[1].zone, "");
}

TEST(OverlayValidation, AnEntryZoneThatIsNoZoneIsRefused)
{
  const auto overlay = overlay_from(
    "roundabouts:\n  - {id: rb, ring_edges: [1362], entries: [{id: en, edge: 1366, zone: nozone}]}\n");
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), overlay), "overlay.unknown_ref"));
}

TEST(OverlayRules, AgreeingEncodingsBuild)
{
  EXPECT_TRUE(rule_issues(
      std::string(LINES) +
      "signals:\n  - {id: tl, stop_line: sl_signal, movements: [{id: m, from_edge: 1, to_edge: 2}]}\n"
      "signs:\n  - {id: sg_stop, type: stop, stop_line: sl_stop, edge: 1, offset_m: 0.6}\n"
      "  - {id: sg_yield, type: yield, stop_line: sl_yield, edge: 2, offset_m: 0.6}\n"
      "  - {id: sg_round, type: roundabout, edge: 2, offset_m: 0.1}\n").empty());
}

TEST(OverlayRules, ASignalMayOnlyControlASignalLine)
{
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) +
        "signals:\n  - {id: tl, stop_line: sl_stop, movements: [{id: m, from_edge: 1, to_edge: 2}]}\n"
        "  - {id: tl2, stop_line: sl_signal, movements: [{id: m2, from_edge: 1, to_edge: 2}]}\n"),
      "overlay.rule_conflict"));
}

TEST(OverlayRules, EverySignalLineNeedsASignal)
{
  EXPECT_TRUE(has_code(rule_issues(LINES), "overlay.rule_conflict"));
}

TEST(OverlayRules, AStopOrYieldSignNamesALineOfItsOwnKind)
{
  const auto signal = std::string(
    "signals:\n  - {id: tl, stop_line: sl_signal, movements: [{id: m, from_edge: 1, to_edge: 2}]}\n");
  // A stop sign on a yield line: the entry would say yield and stop at once.
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) + signal +
        "signs:\n  - {id: s, type: stop, stop_line: sl_yield, edge: 2, offset_m: 0.6}\n"),
      "overlay.rule_conflict"));
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) + signal +
        "signs:\n  - {id: s, type: yield, stop_line: sl_stop, edge: 1, offset_m: 0.6}\n"),
      "overlay.rule_conflict"));
  // A stop sign that names no line, or an unknown one.
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) + signal + "signs:\n  - {id: s, type: stop, edge: 1, offset_m: 0.6}\n"),
      "overlay.rule_conflict"));
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) + signal +
        "signs:\n  - {id: s, type: stop, stop_line: nowhere, edge: 1, offset_m: 0.6}\n"),
      "overlay.unknown_ref"));
  // Only a rule sign names a line.
  EXPECT_TRUE(has_code(
      rule_issues(
        std::string(LINES) + signal +
        "signs:\n  - {id: s, type: parking, stop_line: sl_stop, edge: 1, offset_m: 0.6}\n"),
      "overlay.rule_conflict"));
}

TEST(OverlayRules, ARoundaboutEntryOnlyYields)
{
  const std::string ring =
    "roundabouts:\n  - {id: rb, ring_edges: [3], entries: [{id: en, edge: 1}, {id: en2, edge: 2}]}\n";
  const std::string signal =
    "signals:\n  - {id: tl, stop_line: sl_signal, movements: [{id: m, from_edge: 1, to_edge: 2}]}\n";
  // sl_stop sits on entry edge 1, sl_yield on entry edge 2: only the stop line conflicts.
  const auto issues = rule_issues(std::string(LINES) + signal + ring);
  EXPECT_TRUE(has_code(issues, "overlay.rule_conflict"));
  EXPECT_EQ(issues.size(), 1U);
}

TEST(OverlayRules, ThePracticeOverlayHasOneRulePerApproach)
{
  const auto course = practice_course();
  // The ring entry from node 342 yields: its line, its roundabout entry and the ring zone agree,
  // and no stop sign contradicts them.
  EXPECT_EQ(course->find_landmark("sl_ring_342")->kind, LandmarkKind::StopLine);
  for (const auto & sign : course->overlay().signs) {
    EXPECT_NE(sign.type, "stop") << sign.id;
  }
}

TEST(OverlayValidation, AcceptsEmptyAndRejectsMalformedYaml)
{
  EXPECT_NO_THROW(overlay_from(""));
  try {
    parse_overlay("course: [unterminated", "inline");
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.yaml"));
  }
  try {
    load_overlay_file(data_path("nope.yaml"));
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.unreadable"));
  }
}

TEST(OverlayValidation, StructuralProblemsAreAllListed)
{
  try {
    parse_overlay(
      "course: {revision: '1', traffic_side: sideways}\n"
      "stop_lines:\n  - {id: s1, edge: abc, offset_m: 0.1, kind: stop}\n"
      "  - {id: s2, offset_m: 0.1, kind: wobble, extra: 1}\n"
      "mystery: 1\n",
      "inline");
    FAIL() << "bad overlay was accepted";
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.traffic_side"));
    EXPECT_TRUE(error.has_code("overlay.structure"));
    EXPECT_TRUE(error.has_code("overlay.value"));
    EXPECT_GE(error.issues().size(), 6U);
  }
}

TEST(OverlayValidation, DuplicateIdsAcrossTheWholeOverlayAreRejected)
{
  try {
    overlay_from(
      "stop_lines:\n  - {id: x, edge: 1, offset_m: 0.1, kind: stop}\n"
      "crosswalks:\n  - {id: x, edge: 1, offset_m: 0.1, length_m: 0.1}\n");
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.duplicate_id"));
  }
}

TEST(OverlayValidation, FinishLinesShareTheIdNamespaceAndMustFitTheirEdge)
{
  try {
    overlay_from(
      "stop_lines:\n  - {id: x, edge: 1, offset_m: 0.1, kind: stop}\n"
      "finish_lines:\n  - {id: x, edge: 1, offset_m: 0.1}\n");
    FAIL();
  } catch (const CourseError & error) {
    EXPECT_TRUE(error.has_code("overlay.duplicate_id"));
  }
  const auto graph = parse_graphml(
    tiny_graphml({{"1", {0, 0}}, {"2", {2, 0}}}, {{"1", "2", "1"}}), "tiny");
  const auto build = [&](const std::string & line) {
      return CourseSnapshot::build(graph, overlay_from("finish_lines:\n  - " + line + "\n"));
    };
  EXPECT_NO_THROW(build("{id: f, edge: 1, offset_m: 1.5}"));
  for (const char * bad : {"{id: f, edge: 1, offset_m: 2.5}", "{id: f, edge: 9, offset_m: 0.5}"}) {
    try {
      build(bad);
      FAIL() << bad;
    } catch (const CourseError & error) {
      EXPECT_TRUE(error.has_code("overlay.offset_range") || error.has_code("overlay.unknown_edge"));
    }
  }
}

TEST(OverlayValidation, AFinishLineMustLieAfterTheStopLinesAndCrosswalksOnItsEdge)
{
  const auto graph = parse_graphml(
    tiny_graphml({{"1", {0, 0}}, {"2", {10, 0}}, {"3", {20, 0}}}, {{"1", "2", "1"}, {"2", "3", "2"}}),
    "tiny");
  const auto build = [&](const std::string & finish_edge, const std::string & finish_offset) {
      return CourseSnapshot::build(
        graph, overlay_from(
          "stop_lines:\n  - {id: sl, edge: 1, offset_m: 2.0, kind: stop}\n"
          "crosswalks:\n  - {id: cw, edge: 1, offset_m: 4.0, length_m: 1.0}\n"
          "finish_lines:\n  - {id: f, edge: " + finish_edge + ", offset_m: " + finish_offset + "}\n"));
    };
  EXPECT_NO_THROW(build("1", "5.5"));
  EXPECT_NO_THROW(build("2", "0.5"));  // another edge: no order to check
  for (const char * offset : {"1.0", "4.5", "5.0"}) {  // before the stop line / inside / at the far end
    try {
      build("1", offset);
      FAIL() << offset;
    } catch (const CourseError & error) {
      EXPECT_TRUE(error.has_code("overlay.item_order")) << offset;
    }
  }
}

TEST(OverlayValidation, UnresolvedReferencesAreAllListed)
{
  const auto overlay = overlay_from(
    "starts:\n  - {id: st, node: 99999, yaw_rad: 0}\n"
    "stop_lines:\n  - {id: sl, edge: 424242, offset_m: 0.1, kind: stop}\n"
    "  - {id: sl2, edge: 1073, offset_m: 5.0, kind: stop}\n"
    "signals:\n  - id: sg\n    stop_line: missing_line\n    movements:\n"
    "      - {id: mv, from_edge: 1073, to_edge: 1075}\n"
    "zones:\n  - {id: z, kind: k, edges: [777777], rules: [{type: t}]}\n"
    "roundabouts:\n  - {id: rb, ring_edges: [1362], ring_zone: nozone,\n"
    "     entries: [{id: en, edge: 888888}]}\n");
  const auto issues = issues_of_build(real_graph(), overlay);
  EXPECT_TRUE(has_code(issues, "overlay.unknown_node"));
  EXPECT_TRUE(has_code(issues, "overlay.unknown_edge"));
  EXPECT_TRUE(has_code(issues, "overlay.offset_range"));
  EXPECT_TRUE(has_code(issues, "overlay.unknown_ref"));
  EXPECT_TRUE(has_code(issues, "overlay.discontinuous_movement"));
  EXPECT_TRUE(has_code(issues, "overlay.unknown_rule"));
  EXPECT_GE(issues.size(), 8U);
}

TEST(OverlayValidation, ACrosswalkStartsOnItsEdgeAndMayRunOnPastItsEnd)
{
  // Painted crosswalks are 0.35 m long and straddle graph nodes (T8g): only the near edge, in the
  // direction of travel, must lie on the edge. Edge 1073 is 0.80 m long.
  auto overlay = minimal_overlay(TrafficSide::KeepRight);
  overlay.crosswalks.push_back({"runs_on", 1073, 0.70, 0.35});
  EXPECT_TRUE(issues_of_build(real_graph(), overlay).empty());
  overlay.crosswalks.push_back({"starts_past", 1073, 0.85, 0.35});
  overlay.crosswalks.push_back({"no_length", 1073, 0.10, 0.0});
  const auto issues = issues_of_build(real_graph(), overlay);
  EXPECT_EQ(issues.size(), 2U);
  EXPECT_TRUE(has_code(issues, "overlay.offset_range"));
  EXPECT_TRUE(has_code(issues, "overlay.value"));
}

TEST(OverlayValidation, ACrosswalkNamesTheZoneItsCrossingIsObservedIn)
{
  // T12: a route task yields to a crosswalk through its zone, named on the crosswalk the way a
  // roundabout names its ring zone. The zone must exist.
  const auto named = overlay_from(
    "crosswalks:\n  - {id: cw, edge: 1073, offset_m: 0.1, length_m: 0.3, zone: z_cw}\n"
    "zones:\n  - {id: z_cw, kind: crosswalk, polygon: [[0, 0], [1, 0], [1, 1]],\n"
    "     rules: [{type: yield_to_pedestrians}]}\n");
  ASSERT_EQ(named.crosswalks.size(), 1U);
  EXPECT_EQ(named.crosswalks[0].zone, "z_cw");
  EXPECT_TRUE(issues_of_build(real_graph(), named).empty());
  const auto missing = overlay_from(
    "crosswalks:\n  - {id: cw, edge: 1073, offset_m: 0.1, length_m: 0.3, zone: nozone}\n");
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), missing), "overlay.unknown_ref"));
  // Without a zone the crosswalk is a landmark only (Basic's is observed by the camera and scan).
  EXPECT_TRUE(overlay_from(
    "crosswalks:\n  - {id: cw, edge: 1073, offset_m: 0.1, length_m: 0.3}\n").crosswalks[0].zone.empty());
}

TEST(OverlayValidation, AStopLineNamesTheZoneItsJunctionIsObservedIn)
{
  // T12 rules: a route task stops at a stop line, then goes when its conflict area is seen clear,
  // through the zone named on the line as on a crosswalk. The zone must exist.
  const auto named = overlay_from(
    "stop_lines:\n  - {id: sl, edge: 1073, offset_m: 0.1, kind: stop, zone: z_junction}\n"
    "zones:\n  - {id: z_junction, kind: junction, polygon: [[0, 0], [1, 0], [1, 1]],\n"
    "     rules: [{type: require_clear}]}\n");
  ASSERT_EQ(named.stop_lines.size(), 1U);
  EXPECT_EQ(named.stop_lines[0].zone, "z_junction");
  EXPECT_TRUE(issues_of_build(real_graph(), named).empty());
  const auto missing = overlay_from(
    "stop_lines:\n  - {id: sl, edge: 1073, offset_m: 0.1, kind: stop, zone: nozone}\n");
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), missing), "overlay.unknown_ref"));
  EXPECT_TRUE(overlay_from(
    "stop_lines:\n  - {id: sl, edge: 1073, offset_m: 0.1, kind: stop}\n").stop_lines[0].zone.empty());
}

TEST(OverlayValidation, GraphPinMismatchIsReported)
{
  auto overlay = minimal_overlay(TrafficSide::KeepRight);
  overlay.graph_sha256 = std::string(64, '0');
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), overlay), "overlay.graph_mismatch"));
  overlay.graph_sha256 = TECHFEST_SHA256;
  EXPECT_TRUE(issues_of_build(real_graph(), overlay).empty());
}

TEST(OverlayValidation, AmbiguousStartHeadingIsRefused)
{
  // Three edges leave node 51 in keep-left, so a heading must be given.
  auto overlay = minimal_overlay(TrafficSide::KeepLeft);
  overlay.starts.push_back({"s", "51", 0.0, 0.0, std::nullopt});
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), overlay), "overlay.start_heading"));
}

TEST(OverlayValidation, ZoneNeedsGeometryAndRules)
{
  const auto overlay = overlay_from("zones:\n  - {id: z, kind: fog}\n");
  EXPECT_TRUE(has_code(issues_of_build(real_graph(), overlay), "overlay.value"));
}

// T8f-a: the one parse of an edge ID carried as text in ROS messages.
TEST(EdgeIdText, ParsesWholeNumbersInRangeAndNothingElse)
{
  EXPECT_EQ(parse_edge_id("1069"), std::optional<EdgeId>(1069));
  EXPECT_EQ(parse_edge_id("0"), std::optional<EdgeId>(0));
  EXPECT_EQ(parse_edge_id("65535"), std::optional<EdgeId>(65535));
  for (const std::string bad : {"", "65536", "-1", "12a", " 12", "1.5", "edge"}) {
    EXPECT_FALSE(parse_edge_id(bad)) << bad;
  }
  EXPECT_EQ(edge_id_text(1069), "1069");
}

// ---------------------------------------------------------------- practice courses (T8f-d)

TEST(PracticeCourses, BasicIsOneStraightLaneWithItsMarksAsOverlayItems)
{
  const auto course = CourseSnapshot::build(
    load_graphml_file(data_path("practice_basic_graph.graphml")),
    load_overlay_file(data_path("practice_basic_overlay.yaml")));
  ASSERT_EQ(course->edges().size(), 1U);
  EXPECT_NEAR(course->edges()[0].length_m, 7.65, 1e-12);
  EXPECT_EQ(course->traffic_side(), TrafficSide::KeepRight);
  const StartPose * start = course->find_start("start_basic");
  ASSERT_NE(start, nullptr);
  EXPECT_DOUBLE_EQ(start->x, 0.0);
  EXPECT_DOUBLE_EQ(start->y, 0.0);
  EXPECT_DOUBLE_EQ(start->yaw_rad, 0.0);
  // The marks sit where the Basic scene drew them: world x 1.15, 2.30 and 6.00.
  const Landmark * line = course->find_landmark("basic_stop_line");
  ASSERT_NE(line, nullptr);
  EXPECT_EQ(line->kind, LandmarkKind::StopLine);
  EXPECT_NEAR(line->x, 1.15, 1e-12);
  const Landmark * crosswalk = course->find_landmark("basic_crosswalk");
  ASSERT_NE(crosswalk, nullptr);
  EXPECT_NEAR(crosswalk->x, 2.30, 1e-12);
  EXPECT_NEAR(course->overlay().crosswalks[0].length_m, 0.27, 1e-12);
  const Landmark * finish = course->find_landmark("basic_finish");
  ASSERT_NE(finish, nullptr);
  EXPECT_EQ(finish->kind, LandmarkKind::FinishLine);
  EXPECT_STREQ(to_string(finish->kind), "finish_line");
  EXPECT_NEAR(finish->x, 6.00, 1e-12);
  EXPECT_NEAR(finish->y, 0.0, 1e-12);
  EXPECT_NEAR(finish->yaw_rad, 0.0, 1e-12);
}

TEST(PracticeCourses, QualificationIsAStraightAnArcOfChordsAndAStraight)
{
  const auto course = CourseSnapshot::build(
    load_graphml_file(data_path("practice_qualification_graph.graphml")),
    load_overlay_file(data_path("practice_qualification_overlay.yaml")));
  const auto & edges = course->edges();
  ASSERT_EQ(edges.size(), 40U);  // straight, 38 chords, straight
  const auto yaw_of = [&](const Edge & edge) {
      const Node * a = course->find_node(edge.from);
      const Node * b = course->find_node(edge.to);
      return std::atan2(b->y - a->y, b->x - a->x);
    };
  double length = 0.0;
  double largest_turn = 0.0;
  for (std::size_t i = 0; i < edges.size(); ++i) {
    length += edges[i].length_m;
    if (i + 1 < edges.size()) {EXPECT_EQ(edges[i].to, edges[i + 1].from);}  // one chain
    if (i > 0) {largest_turn = std::max(largest_turn, std::abs(yaw_of(edges[i]) - yaw_of(edges[i - 1])));}
  }
  EXPECT_LE(largest_turn, 0.02 + 1e-9);
  // The arc: radius 1.5 m about (1.5, 1.5), 0.75 rad, ending where the Qualification scene's arc ended.
  const Node * arc_end = course->find_node(edges[38].to);
  EXPECT_NEAR(std::hypot(arc_end->x - 1.5, arc_end->y - 1.5), 1.5, 1e-9);
  EXPECT_NEAR(arc_end->x, 2.5224581400350012, 1e-9);
  EXPECT_NEAR(arc_end->y, 0.40246669668926865, 1e-9);
  EXPECT_NEAR(yaw_of(edges[39]), 0.75, 1e-9);
  EXPECT_NEAR(length, 2.0 + 1.125 + 2.55, 1e-3);
  const StartPose * start = course->find_start("start_qualification");
  ASSERT_NE(start, nullptr);
  EXPECT_DOUBLE_EQ(start->x, 0.0);
}

}  // namespace
}  // namespace uamc_course
