// The conversion of a seen course mark into a T3a LandmarkEvent (source camera), and the binding of
// a mark to an overlay landmark ID from the course snapshot and the route.
#include <array>
#include <memory>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"

#include "landmark_events.hpp"
#include "observation_pipeline.hpp"

namespace uamc
{
namespace
{
using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::ObservationMeta;

// An 8 x 6 m rectangle driven anticlockwise on edges 1 to 4 (south, east, north, west), with a
// stop line and a crosswalk, so the route has more than one landmark of a kind.
struct Rectangle
{
  std::shared_ptr<const uamc_course::CourseSnapshot> course;
  std::shared_ptr<const uamc_course::ArcLengthPath> route;

  explicit Rectangle(bool ambiguous_sign = false)
  {
    std::ostringstream xml;
    xml << "<?xml version='1.0'?>\n<graphml xmlns=\"http://graphml.graphdrawing.org/xmlns\">\n"
        << "<key id=\"d0\" for=\"node\" attr.name=\"x\" attr.type=\"double\"/>\n"
        << "<key id=\"d1\" for=\"node\" attr.name=\"y\" attr.type=\"double\"/>\n"
        << "<key id=\"d2\" for=\"edge\" attr.name=\"dotted\" attr.type=\"boolean\"/>\n"
        << "<graph edgedefault=\"directed\">\n";
    const std::vector<std::pair<std::string, std::pair<double, double>>> nodes = {
      {"N0", {0, 0}}, {"N1", {8, 0}}, {"N2", {8, 6}}, {"N3", {0, 6}}};
    for (const auto & node : nodes) {
      xml << "<node id=\"" << node.first << "\"><data key=\"d0\">" << node.second.first
          << "</data><data key=\"d1\">" << node.second.second << "</data></node>\n";
    }
    const std::vector<std::array<std::string, 3>> edges = {
      {"N0", "N1", "1"}, {"N1", "N2", "2"}, {"N2", "N3", "3"}, {"N3", "N0", "4"}};
    for (const auto & edge : edges) {
      xml << "<edge source=\"" << edge[0] << "\" target=\"" << edge[1] << "\" id=\"" << edge[2]
          << "\"><data key=\"d2\">false</data></edge>\n";
    }
    xml << "</graph></graphml>\n";
    uamc_course::Overlay overlay;
    overlay.id = "synthetic";
    overlay.revision = "1";
    overlay.source = "unit test";
    overlay.starts.push_back({"start", "N0", 0.0, 0.0, 0.0});
    overlay.stop_lines.push_back({"sl_1", 1, 4.0, "stop"});
    overlay.crosswalks.push_back({"cw_3", 3, 4.0, 0.3});
    overlay.signs.push_back({"sign_2", "stop", 2, 3.0, "sl_1"});
    if (ambiguous_sign) {
      overlay.signs.push_back({"sign_2b", "stop", 2, 3.10, "sl_1"});
    }
    overlay.signs.push_back({"sign_3", "roundabout", 3, 5.0});
    overlay.stop_lines.push_back({"sl_sig", 3, 2.0, "signal"});
    overlay.signals.push_back({"tl_3", "sl_sig", {{"tl_3_to_4", 3, 4}}});
    course = uamc_course::CourseSnapshot::build(
      uamc_course::parse_graphml(xml.str(), "rectangle"), std::move(overlay));
    const auto built = uamc_course::build_reference(*course, {1, 2, 3, 4});
    EXPECT_TRUE(built.ok());
    route = std::make_shared<const uamc_course::ArcLengthPath>(*built.path);
  }
};

CourseMarkings marks(bool stop, bool crosswalk, bool finish)
{
  CourseMarkings result;
  result.valid = true;
  result.stop_line = {stop, 0.62, 0.03, 0.04};
  result.crosswalk = {crosswalk, 1.05, -0.02, 0.0};
  result.finish = {finish, 0.90, 0.0, 0.0};
  return result;
}

std_msgs::msg::Header header()
{
  std_msgs::msg::Header value;
  value.stamp.sec = 12;
  value.stamp.nanosec = 340000000;
  value.frame_id = "base_link";
  return value;
}

TEST(LandmarkEvents, EachObservedMarkBecomesOneCameraEventWithItsBodyRelativeGeometry)
{
  const auto events = landmark_events(marks(true, true, true), header(), {});
  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0].kind, LandmarkEvent::KIND_STOP_LINE);
  EXPECT_EQ(events[1].kind, LandmarkEvent::KIND_CROSSWALK);
  EXPECT_EQ(events[2].kind, LandmarkEvent::KIND_FINISH);
  const auto & stop = events[0];
  EXPECT_EQ(stop.event, LandmarkEvent::EVENT_OBSERVED);
  EXPECT_EQ(stop.header.frame_id, "base_link");
  EXPECT_EQ(stop.header.stamp.sec, 12);
  EXPECT_TRUE(stop.ahead_valid);
  EXPECT_DOUBLE_EQ(stop.ahead_m, 0.62);
  EXPECT_DOUBLE_EQ(stop.lateral_m, 0.03);
  EXPECT_DOUBLE_EQ(stop.yaw_rad, 0.04);
  EXPECT_GT(stop.ahead_variance_m2, 0.0);
  EXPECT_FALSE(stop.along_route_valid) << "a camera does not know the route position";
  EXPECT_EQ(stop.meta.source, ObservationMeta::SOURCE_CAMERA);
  EXPECT_EQ(stop.meta.source_id, "lane_perception");
  EXPECT_TRUE(stop.meta.valid);
  EXPECT_TRUE(stop.landmark_id.empty()) << "no course, so nothing to bind to";
}

TEST(LandmarkEvents, AnUnobservedOrInvalidViewPublishesNothing)
{
  EXPECT_TRUE(landmark_events(marks(false, false, false), header(), {}).empty());
  auto invalid = marks(true, true, true);
  invalid.valid = false;
  EXPECT_TRUE(landmark_events(invalid, header(), {}).empty());
}

TEST(LandmarkBinder, NamesTheOverlayLandmarkOfThatKindNearTheSeenPosition)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  // Edge 1 is the first 8 m of the route (less the corner rounding), the stop line is 4 m along it.
  EXPECT_EQ(binder.bind(uamc_course::LandmarkKind::StopLine, 1.0, 3.0), "sl_1");
  EXPECT_EQ(binder.bind(uamc_course::LandmarkKind::StopLine, 0.62, 3.4), "sl_1");
  // The crosswalk is on edge 3: about 8 + 6 + 4 m along.
  const double crosswalk_s = rectangle.route->s_of_edge_offset(3, 4.0).front();
  EXPECT_EQ(binder.bind(uamc_course::LandmarkKind::Crosswalk, 1.0, crosswalk_s - 1.0), "cw_3");
}

TEST(LandmarkBinder, NamesNothingWhenNoLandmarkOfThatKindIsNearOrTheKindIsWrong)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  EXPECT_TRUE(binder.bind(uamc_course::LandmarkKind::StopLine, 1.0, 10.0).empty());
  EXPECT_TRUE(binder.bind(uamc_course::LandmarkKind::StopLine, 1.0, 0.0).empty());
  EXPECT_TRUE(binder.bind(uamc_course::LandmarkKind::Crosswalk, 1.0, 3.0).empty())
    << "the stop line is not a crosswalk";
}

TEST(LandmarkBinder, BindsAConfirmedSignToTheNextOneOfThatTypeAheadOnTheRoute)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  const double stop_s = rectangle.route->s_of_edge_offset(2, 3.0).front();
  const double round_s = rectangle.route->s_of_edge_offset(3, 5.0).front();
  // The matching sign is found by its overlay type, in front of the car, whatever the range read.
  EXPECT_EQ(binder.bind_next_sign("stop", stop_s - 1.0, 3.0), "sign_2");
  EXPECT_EQ(binder.bind_next_sign("roundabout", round_s - 1.0, 3.0), "sign_3");
  // Just passed it: still in view for a moment, so a short way behind still binds.
  EXPECT_EQ(binder.bind_next_sign("stop", stop_s + 0.3, 3.0), "sign_2");
}

TEST(LandmarkBinder, ASignOfAnotherTypeTooFarAheadOrBehindIsNotBound)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  const double stop_s = rectangle.route->s_of_edge_offset(2, 3.0).front();
  EXPECT_TRUE(binder.bind_next_sign("parking", stop_s - 1.0, 3.0).empty()) << "no such type";
  EXPECT_TRUE(binder.bind_next_sign("stop", stop_s - 4.0, 3.0).empty()) << "too far ahead";
  EXPECT_TRUE(binder.bind_next_sign("stop", stop_s + 2.0, 3.0).empty()) << "already behind";
  EXPECT_TRUE(binder.bind_next_sign("roundabout", stop_s - 1.0, 3.0).empty())
    << "the roundabout sign is not the next sign of its type within reach";
}

TEST(LandmarkBinder, BindsALightToTheNextSignalAheadWithAllItsMovements)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  const double light_s = rectangle.route->s_of_edge_offset(3, 2.0).front();
  const auto bound = binder.bind_next_signal(light_s - 1.5, 3.0);
  ASSERT_TRUE(bound.has_value());
  EXPECT_EQ(bound->signal_id, "tl_3");
  ASSERT_EQ(bound->movement_ids.size(), 1u);
  EXPECT_EQ(bound->movement_ids[0], "tl_3_to_4");
  EXPECT_FALSE(binder.bind_next_signal(light_s - 5.0, 3.0).has_value());
  EXPECT_FALSE(binder.bind_next_signal(light_s + 2.0, 3.0).has_value());
}

TEST(LandmarkEvents, ABinderAndARoutePositionFillTheLandmarkIdOfStopLineAndCrosswalk)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  const double crosswalk_s = rectangle.route->s_of_edge_offset(3, 4.0).front();
  auto seen = marks(true, true, true);
  seen.stop_line.distance_m = 1.0;
  seen.crosswalk.distance_m = 1.0;
  // The car is 1 m before the stop line: no crosswalk is near, so that event stays unassociated.
  auto events = landmark_events(seen, header(), LandmarkContext{&binder, 3.0});
  ASSERT_EQ(events.size(), 3u);
  EXPECT_EQ(events[0].landmark_id, "sl_1");
  EXPECT_TRUE(events[1].landmark_id.empty());
  EXPECT_TRUE(events[2].landmark_id.empty()) << "the finish is not an overlay landmark";
  events = landmark_events(seen, header(), LandmarkContext{&binder, crosswalk_s - 1.0});
  EXPECT_EQ(events[1].landmark_id, "cw_3");
  // With a binder but no route position the events stay unassociated.
  events = landmark_events(seen, header(), LandmarkContext{&binder, std::nullopt});
  EXPECT_TRUE(events[0].landmark_id.empty());
}
TEST(LandmarkEvents, MeasuredSignUsesBodyGeometryNotThePerturbedMapPrior)
{
  const Rectangle rectangle;
  const LandmarkBinder binder(rectangle.course, rectangle.route);
  const auto * anchor = rectangle.course->find_landmark("sign_2");
  const auto s = rectangle.route->s_of_edge_offset(2, 3.0).front();
  const tf2::Transform map_from_body(
    tf2::Quaternion(tf2::Vector3(0, 0, 1), anchor->yaw_rad), {anchor->x, anchor->y - 1.1, 0});
  observation::SignSeen sign{"stop", 0.9, 3, 5, {true, 1.0, -0.30, 1.044, -0.29, 0.007}};
  const auto event = binder.measured_sign(sign, header(), map_from_body.inverse(), s - 1.1);
  ASSERT_TRUE(event);
  EXPECT_EQ(event->landmark_id, "sign_2");
  EXPECT_EQ(event->kind, LandmarkEvent::KIND_SIGN);
  EXPECT_EQ(event->header, header());
  ASSERT_EQ(event->meta.inputs.size(), 1u);
  EXPECT_EQ(event->meta.inputs[0].stamp, header().stamp);
  EXPECT_DOUBLE_EQ(event->ahead_m, 1.0);
  EXPECT_DOUBLE_EQ(event->lateral_m, -0.30);
  EXPECT_DOUBLE_EQ(event->ahead_variance_m2, 0.007);
  EXPECT_TRUE(event->ahead_valid);
  EXPECT_FALSE(event->along_route_valid);

  EXPECT_FALSE(binder.measured_sign(sign, header(), map_from_body.inverse(), s - 4.0));
  auto wrong_frame = header();
  wrong_frame.frame_id = "map";
  EXPECT_FALSE(binder.measured_sign(sign, wrong_frame, map_from_body.inverse(), s - 1.1));
  sign.placement.left_m = 0.30;
  EXPECT_FALSE(binder.measured_sign(sign, header(), map_from_body.inverse(), s - 1.1));
  sign.placement.left_m = -0.30;
  sign.sign_class = "parking";
  EXPECT_FALSE(binder.measured_sign(sign, header(), map_from_body.inverse(), s - 1.1));

  const Rectangle ambiguous(true);
  const LandmarkBinder ambiguous_binder(ambiguous.course, ambiguous.route);
  sign.sign_class = "stop";
  EXPECT_FALSE(ambiguous_binder.measured_sign(sign, header(), map_from_body.inverse(), s - 1.1));
}
}  // namespace
}  // namespace uamc
