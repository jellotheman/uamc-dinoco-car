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
  // The centre is the course library's circle, read from the snapshot, not recomputed here.
  const auto ring_item = fixture().value("snapshot").toObject().value("roundabouts").toArray().at(0).toObject();
  EXPECT_DOUBLE_EQ(model->roundabouts[0].centre.x(), ring_item.value("centre_x").toDouble());
  EXPECT_DOUBLE_EQ(model->roundabouts[0].centre.y(), ring_item.value("centre_y").toDouble());
}

TEST(CourseModel, TheRouteIsTheDeclaredOne)
{
  const auto model = parse_course_view(fixture());
  ASSERT_TRUE(model);
  EXPECT_EQ(model->route.start, "start_route");
  EXPECT_EQ(model->route.to, "227");
  EXPECT_EQ(model->route.edges.size(), 77u);
  EXPECT_NEAR(model->route.length_m, 30.49, 0.01);
  ASSERT_GT(model->route.points.size(), 400u);

  // The route is drawn from the exported reference points: it starts at the declared start.
  EXPECT_NEAR(model->route.points.front().x(), 15.29, 1e-6);
  EXPECT_NEAR(model->route.points.front().y(), 1.54, 1e-6);
}

TEST(CourseModel, NoRouteMeansNothingToDraw)
{
  auto document = fixture();
  auto snapshot = document.value("snapshot").toObject();
  snapshot.remove("planned_route");
  document.insert("snapshot", snapshot);
  const auto model = parse_course_view(document);
  ASSERT_TRUE(model);
  EXPECT_TRUE(model->route.points.empty());
}

QJsonObject practice_fixture(const std::string & name)
{
  std::ifstream file(std::string(UAMC_OPERATOR_TEST_DATA_DIR) + "/course_view_" + name + ".json");
  std::stringstream text;
  text << file.rdbuf();
  return QJsonDocument::fromJson(QByteArray::fromStdString(text.str())).object();
}

TEST(CourseModel, DrawsTheBasicPracticeCourseFromItsSnapshot)
{
  const auto model = parse_course_view(practice_fixture("basic"));
  ASSERT_TRUE(model);
  ASSERT_EQ(model->lanes.size(), 1u);
  EXPECT_NEAR(model->lanes[0].from.x(), -0.5, 1e-9);
  EXPECT_NEAR(model->lanes[0].to.x(), 7.15, 1e-9);
  EXPECT_NEAR(model->lane_width_m, 0.35, 1e-9);  // the manifest's lane paint, not a default
  ASSERT_EQ(model->stop_lines.size(), 1u);
  EXPECT_EQ(model->stop_lines[0].id, "basic_stop_line");
  EXPECT_NEAR(model->stop_lines[0].at.x, 1.15, 1e-9);
  ASSERT_EQ(model->crosswalks.size(), 1u);
  EXPECT_EQ(model->crosswalks[0].id, "basic_crosswalk");
  ASSERT_EQ(model->finish_lines.size(), 1u);
  EXPECT_EQ(model->finish_lines[0].id, "basic_finish");
  EXPECT_NEAR(model->finish_lines[0].at.x, 6.0, 1e-9);
  EXPECT_TRUE(model->route.points.empty());
}

TEST(CourseModel, DrawsTheQualificationArcAsTheGraphsChords)
{
  const auto model = parse_course_view(practice_fixture("qualification"));
  ASSERT_TRUE(model);
  ASSERT_EQ(model->lanes.size(), 40u);
  EXPECT_TRUE(model->stop_lines.empty() && model->finish_lines.empty());
  for (size_t i = 1; i < model->lanes.size(); ++i) {
    EXPECT_NEAR(model->lanes[i - 1].to.x(), model->lanes[i].from.x(), 1e-9);
  }
}

TEST(CourseModel, ReadsAnArchivedScenesSegmentsForRecordingsWithoutACourseView)
{
  // The scene block an archived session holds: a straight, then a left arc (radius 1.5, 0.75 rad).
  const auto scene = QJsonDocument::fromJson(R"({"clear_lane_width_m": 0.35, "segments": [
    {"kind": "straight", "start": [-0.5, 0, 0], "end": [1.5, 0, 0], "length_m": 2.0},
    {"kind": "arc", "start": [1.5, 0, 0], "end": [2.5224581, 0.4024667, 0.75], "length_m": 1.125,
     "radius_m": 1.5, "turn_rad": 0.75}]})").object();
  const auto model = legacy_course_model(scene);
  ASSERT_TRUE(model);
  EXPECT_NEAR(model->lane_width_m, 0.35, 1e-9);
  EXPECT_GT(model->lanes.size(), 40u);
  EXPECT_NEAR(model->lanes.front().from.x(), -0.5, 1e-9);
  EXPECT_NEAR(model->lanes.back().to.x(), 2.5224581, 1e-6);
  EXPECT_NEAR(model->lanes.back().to.y(), 0.4024667, 1e-6);
  for (size_t i = 1; i < model->lanes.size(); ++i) {
    EXPECT_NEAR(model->lanes[i - 1].to.y(), model->lanes[i].from.y(), 1e-9);
  }
  EXPECT_FALSE(legacy_course_model({}));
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
