#include <cmath>
#include <fstream>
#include <sstream>
#include <string>

#include <QJsonArray>
#include <QJsonDocument>
#include <QJsonObject>

#include "course_model.hpp"
#include "gtest/gtest.h"

namespace uamc
{
namespace
{
QJsonObject fixture()
{
  std::ifstream file(std::string(UAMC_OPERATOR_TEST_DATA_DIR) + "/course_view_intermediate.json");
  std::stringstream text;
  text << file.rdbuf();
  return QJsonDocument::fromJson(QByteArray::fromStdString(text.str())).object();
}

TEST(CourseModel, DrawsTheSectionOfTheExportedSnapshot)
{
  const auto model = parse_course_view(fixture());
  ASSERT_TRUE(model);
  EXPECT_EQ(model->traffic_side, "keep_left");
  EXPECT_EQ(model->lanes.size(), 123u);
  EXPECT_GT(model->bounds.width(), 10.0);
  EXPECT_GT(model->bounds.height(), 10.0);

  // Overlay items arrive keyed by their overlay IDs.
  ASSERT_EQ(model->bays.size(), 2u);
  EXPECT_EQ(model->stop_lines.size(), 3u);
  EXPECT_EQ(model->crosswalks.size(), 1u);
  EXPECT_EQ(model->signs.size(), 4u);
  ASSERT_EQ(model->heads.size(), 1u);
  EXPECT_EQ(model->heads[0].id, "tl_junction");
  EXPECT_EQ(model->heads[0].movements.size(), 3u);
  bool yield_seen = false;
  for (const auto & line : model->stop_lines) {
    if (line.id == "sl_junction_south") {
      EXPECT_EQ(line.signal_id, "tl_junction");  // the light's stop line is coloured by it
      EXPECT_FALSE(line.yield);
    } else {
      EXPECT_TRUE(line.signal_id.empty());
      yield_seen = yield_seen || line.yield;
    }
  }
  EXPECT_TRUE(yield_seen);
}

TEST(CourseModel, FindsTheJunctionAndTheRoundaboutRing)
{
  const auto model = parse_course_view(fixture());
  ASSERT_TRUE(model);
  EXPECT_FALSE(model->junctions.empty());
  ASSERT_EQ(model->roundabouts.size(), 1u);
  EXPECT_EQ(model->roundabouts[0].id, "rb1");
  std::size_t ring = 0;
  for (const auto & lane : model->lanes) {
    ring += lane.ring ? 1 : 0;
  }
  EXPECT_EQ(ring, 8u);
  // The ring is a circle of about 0.7 m radius, so its centre is near every ring node (the
  // label only needs the middle).
  double low = 1e9;
  double high = 0.0;
  for (const auto & lane : model->lanes) {
    if (lane.ring) {
      const double r = std::hypot(lane.from.x() - model->roundabouts[0].centre.x(),
          lane.from.y() - model->roundabouts[0].centre.y());
      low = std::min(low, r);
      high = std::max(high, r);
    }
  }
  EXPECT_GT(low, 0.3);
  EXPECT_LT(high, 1.0);
}

TEST(CourseModel, TheRouteIsTheDeclaredOneAndPosesFollowIt)
{
  const auto model = parse_course_view(fixture());
  ASSERT_TRUE(model);
  EXPECT_EQ(model->route.start, "start_route");
  EXPECT_EQ(model->route.to, "227");
  EXPECT_EQ(model->route.edges.size(), 77u);
  EXPECT_NEAR(model->route.length_m, 30.49, 0.01);
  ASSERT_GT(model->route.points.size(), 400u);

  const auto start = model->pose_on_route(0.0);
  ASSERT_TRUE(start);
  EXPECT_NEAR(start->x, 15.29, 1e-6);
  EXPECT_NEAR(start->y, 1.54, 1e-6);
  EXPECT_NEAR(start->yaw, 1.597, 1e-3);  // the declared start heads north
  // Beyond either end it is clamped to the route.
  EXPECT_NEAR(model->pose_on_route(-3.0)->x, start->x, 1e-9);
  const auto end = model->pose_on_route(1e6);
  ASSERT_TRUE(end);
  EXPECT_NEAR(end->x, model->route.points.back().x(), 1e-9);

  // Half a metre along a nearly straight start is 0.5 m further on.
  const auto along = model->pose_on_route(0.5);
  EXPECT_NEAR(std::hypot(along->x - start->x, along->y - start->y), 0.5, 0.01);
  // d moves the pose to the left of travel; psi turns it.
  const auto left = model->pose_on_route(0.5, 0.1, 0.2);
  EXPECT_NEAR(std::hypot(left->x - along->x, left->y - along->y), 0.1, 1e-9);
  EXPECT_NEAR(left->yaw - along->yaw, 0.2, 1e-9);
  EXPECT_LT(left->x, along->x);  // heading north, left is west
}

TEST(CourseModel, NoRouteMeansNoRoutePose)
{
  auto document = fixture();
  auto snapshot = document.value("snapshot").toObject();
  snapshot.remove("planned_route");
  document.insert("snapshot", snapshot);
  const auto model = parse_course_view(document);
  ASSERT_TRUE(model);
  EXPECT_TRUE(model->route.points.empty());
  EXPECT_FALSE(model->pose_on_route(1.0));
}

TEST(CourseModel, RefusesAnotherSchemaOrAnEmptyScene)
{
  EXPECT_FALSE(parse_course_view({}));
  auto document = fixture();
  document.insert("schema", "uamc.course_view/2");
  EXPECT_FALSE(parse_course_view(document));
  document = fixture();
  auto snapshot = document.value("snapshot").toObject();
  snapshot.insert("edges", QJsonArray());
  document.insert("snapshot", snapshot);
  EXPECT_FALSE(parse_course_view(document));
}

TEST(CourseModel, TheSessionNamesItsFileBesideItself)
{
  const std::string directory = UAMC_OPERATOR_TEST_DATA_DIR;
  QJsonObject session;
  session.insert("course_view", "course_view_intermediate.json");
  EXPECT_TRUE(load_course_view(session, directory + "/session.json"));
  // No entry (an old session, or a recording made before the view existed) or no file: none.
  EXPECT_FALSE(load_course_view({}, directory + "/session.json"));
  session.insert("course_view", "missing.json");
  EXPECT_FALSE(load_course_view(session, directory + "/session.json"));
}
}  // namespace
}  // namespace uamc
