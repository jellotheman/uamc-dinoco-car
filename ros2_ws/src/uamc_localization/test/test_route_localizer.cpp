// Synthetic checks of the route-relative localizer: a car drives the reference route with
// biased odometry and the localizer must keep its route position within bounds from landmark
// snaps, reject implausible ones and report a wrong start instead of jumping.
#include <algorithm>
#include <array>
#include <cmath>
#include <memory>
#include <random>
#include <sstream>
#include <string>
#include <vector>

#include "gtest/gtest.h"
#include "uamc_assessment/angle.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_localization/route_localizer.hpp"

namespace uamc_localization
{
namespace
{
using uamc_assessment::wrap_angle;
using uamc_course::ArcLengthPath;
using uamc_course::CourseSnapshot;

// An 8 x 6 m rectangle driven anticlockwise: edges 1 (south, east-bound), 2 (east, north-bound),
// 3 (north, west-bound), 4 (west, south-bound). Landmarks on every edge.
std::shared_ptr<const CourseSnapshot> rectangle_course()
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
  overlay.starts.push_back({"start_ahead", "N1", -3.0, 0.0, 0.0});
  overlay.starts.push_back({"start_sideways", "N0", 0.0, 2.0, 0.0});
  overlay.starts.push_back({"start_backwards", "N0", 0.0, 0.0, 3.0});
  overlay.stop_lines.push_back({"sl_1", 1, 4.0, "stop"});
  overlay.signs.push_back({"sign_2", "stop", 2, 3.0, "sl_1"});
  overlay.crosswalks.push_back({"cw_3", 3, 4.0, 0.3});
  overlay.signs.push_back({"sign_4", "stop", 4, 2.5, "sl_1"});
  overlay.parking_bays.push_back({"bay_1", 1, "left", 6.0, 0.5, 0.0, 0.7, 0.35, "either"});
  return CourseSnapshot::build(uamc_course::parse_graphml(xml.str(), "rectangle"), std::move(overlay));
}

std::shared_ptr<const ArcLengthPath> route_of(
  const CourseSnapshot & course, const std::vector<uamc_course::EdgeId> & edges)
{
  const auto built = uamc_course::build_reference(course, edges);
  EXPECT_TRUE(built.ok());
  return std::make_shared<const ArcLengthPath>(*built.path);
}

struct Scenario
{
  double speed = 0.2;  // m/s along the route
  double dt = 0.033;
  double scale = 1.0;  // odometry distance / true distance
  double curve_shortfall = 0.0;  // extra shortfall at full curvature (A4: encoder short in turns)
  double yaw_scale = 1.0;
  double yaw_bias = 0.0;  // rad/s
  double snap_noise_m = 0.0;  // along-route error of when the crossing is detected
  double latency_s = 0.10;
  double dropout = 0.0;
  double observed_extra = 0.0;  // metres added to every report (a wrong landmark position)
  double s_start = 0.0;
  double s_end = -1.0;  // route length if negative
  std::uint32_t seed = 7;
};

struct Result
{
  double max_after_snap = 0.0;  // worst |error| in the 0.5 s after an applied snap
  double max_between = 0.0;  // worst |error| otherwise
  int accepted = 0;
  int rejected = 0;
  Status last_status = Status::Uninitialised;
  double final_error = 0.0;
};

struct Driver
{
  Driver(std::shared_ptr<const CourseSnapshot> c, std::shared_ptr<const ArcLengthPath> p, LocalizerConfig config = {})
  : course(std::move(c)), path(std::move(p)), localizer(course, path, config) {}

  std::shared_ptr<const CourseSnapshot> course;
  std::shared_ptr<const ArcLengthPath> path;
  RouteLocalizer localizer;

  Result run(const Scenario & sc, const std::string & start_id)
  {
    Result result;
    const auto * start = course->find_start(start_id);
    EXPECT_NE(start, nullptr);
    const std::string refusal = localizer.start(*start);
    EXPECT_EQ(refusal, "") << refusal;

    std::mt19937 rng(sc.seed);
    std::normal_distribution<double> noise(0.0, 1.0);
    std::uniform_real_distribution<double> uniform(0.0, 1.0);
    const double end = sc.s_end < 0.0 ? path->length() - 0.05 : sc.s_end;
    double s = sc.s_start;
    // The odometry frame is arbitrary: start at (3, -2) heading 0.4 rad.
    double ox = 3.0, oy = -2.0, oyaw = 0.4;
    std::int64_t t_ns = 1'000'000'000;
    localizer.update_odometry({t_ns, ox, oy, oyaw});

    struct Pending
    {
      std::int64_t stamp;
      std::int64_t deliver;
      std::string id;
      bool crossed;
    };
    std::vector<Pending> pending;
    struct Target
    {
      std::string id;
      double s;
      bool fired;
    };
    std::vector<Target> targets;
    for (const char * id : {"sl_1", "sign_2", "cw_3", "sign_4", "bay_1"}) {
      for (const double landmark_s : localizer.landmarks().find(id)->s_m) {
        targets.push_back({id, landmark_s + sc.snap_noise_m * noise(rng), false});
      }
    }
    double window_until = -1.0;
    double now = 0.0;
    while (s < end) {
      const double previous_s = s;
      s = std::min(end, s + sc.speed * sc.dt);
      now += sc.dt;
      t_ns += static_cast<std::int64_t>(sc.dt * 1e9);
      const double kappa = path->at(0.5 * (s + previous_s)).curvature;
      const double ell = (s - previous_s) * sc.scale *
        (1.0 - sc.curve_shortfall * std::min(1.0, std::fabs(kappa) / 2.44));
      const double dyaw_true = wrap_angle(path->at(s).yaw - path->at(previous_s).yaw);
      const double dyaw = dyaw_true * sc.yaw_scale + sc.yaw_bias * sc.dt;
      ox += ell * std::cos(oyaw + dyaw / 2.0);
      oy += ell * std::sin(oyaw + dyaw / 2.0);
      oyaw = wrap_angle(oyaw + dyaw);
      localizer.update_odometry({t_ns, ox, oy, oyaw});

      for (auto & target : targets) {
        if (!target.fired && s >= target.s && previous_s < target.s + 1e-12) {
          target.fired = true;
          if (uniform(rng) >= sc.dropout) {
            pending.push_back({t_ns, t_ns + static_cast<std::int64_t>(sc.latency_s * 1e9), target.id, true});
          }
        }
      }
      for (auto it = pending.begin(); it != pending.end();) {
        if (it->deliver <= t_ns) {
          LandmarkObservation observation;
          observation.stamp_ns = it->stamp;
          observation.landmark_id = it->id;
          observation.crossed = it->crossed;
          observation.ahead_valid = true;
          observation.ahead_m = -sc.observed_extra;  // the car is `extra` past the landmark's place
          observation.ahead_variance_m2 = 0.02 * 0.02;
          const auto record = localizer.snap(observation);
          if (record.outcome == SnapOutcome::Accepted) {
            window_until = now + 0.5;
          }
          it = pending.erase(it);
        } else {
          ++it;
        }
      }
      const double error = localizer.progress().route_s_m - s;
      (now <= window_until ? result.max_after_snap : result.max_between) =
        std::max(now <= window_until ? result.max_after_snap : result.max_between, std::fabs(error));
    }
    const auto progress = localizer.progress();
    result.accepted = progress.snaps_accepted;
    result.rejected = progress.snaps_rejected;
    result.last_status = progress.status;
    result.final_error = progress.route_s_m - s;
    return result;
  }
};

class LocalizerTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    course = rectangle_course();
    one_lap = route_of(*course, {1, 2, 3, 4});
    two_laps = route_of(*course, {1, 2, 3, 4, 1, 2, 3, 4});
  }
  std::shared_ptr<const CourseSnapshot> course;
  std::shared_ptr<const ArcLengthPath> one_lap;
  std::shared_ptr<const ArcLengthPath> two_laps;
};

TEST_F(LocalizerTest, LandmarkIndexPlacesEveryLandmarkOnEachPassOfItsEdge)
{
  LandmarkIndex index(*course, *two_laps);
  ASSERT_NE(index.find("sl_1"), nullptr);
  EXPECT_EQ(index.find("sl_1")->kind, uamc_course::LandmarkKind::StopLine);
  EXPECT_EQ(index.find("sl_1")->s_m.size(), 2U);
  EXPECT_NEAR(index.find("sl_1")->s_m[1] - index.find("sl_1")->s_m[0], two_laps->length() / 2.0, 0.01);
  EXPECT_EQ(index.find("bay_1")->kind, uamc_course::LandmarkKind::ParkingBay);
  // The bay's centre is at (6.0, 0.5); the route's first pass of its edge is the nearest one.
  const auto at_bay = two_laps->at(index.find("bay_1")->s_m[0]);
  EXPECT_NEAR(at_bay.x, 6.0, 0.2);
  EXPECT_LT(index.find("bay_1")->s_m[0], two_laps->length() / 2.0);
  EXPECT_EQ(index.find("nope"), nullptr);
}

TEST_F(LocalizerTest, TheLongestLandmarkGapIsBoundedByPassesOrTheRouteEnds)
{
  const LandmarkIndex index(*course, *one_lap);
  const auto gap = longest_landmark_gap(index, one_lap->length());
  std::vector<double> bounds{0.0, one_lap->length()};
  for (const auto & [id, entry] : index.entries()) {
    bounds.insert(bounds.end(), entry.s_m.begin(), entry.s_m.end());
  }
  std::sort(bounds.begin(), bounds.end());
  double longest = 0.0;
  for (std::size_t i = 1; i < bounds.size(); ++i) {longest = std::max(longest, bounds[i] - bounds[i - 1]);}
  EXPECT_NEAR(gap.length_m(), longest, 1e-9);
  for (const double s : bounds) {
    EXPECT_FALSE(s > gap.from_s_m + 1e-9 && s < gap.to_s_m - 1e-9) << s;
  }
}

TEST(LaneOffsetFromPoints, AStraightLaneGivesTheCarsOffsetAndHeading)
{
  // The lane centre passes 0.05 m to the car's right at the axle and turns 0.1 rad left.
  const double b = std::tan(0.1);
  std::vector<std::pair<double, double>> points;
  for (double x = 0.25; x <= 0.75 + 1e-9; x += 0.05) {points.push_back({x, -0.05 + b * x});}
  const auto lane = lane_offset_from_points(points, 7);
  ASSERT_TRUE(lane);
  EXPECT_EQ(lane->stamp_ns, 7);
  EXPECT_NEAR(lane->d_m, 0.05 * std::cos(0.1), 1e-9);
  EXPECT_NEAR(lane->psi_rad, -0.1, 1e-9);
  EXPECT_FALSE(lane_offset_from_points({{0.3, 0.0}, {0.4, 0.0}, {0.5, 0.0}, {0.6, 0.0}}, 7));
}

TEST_F(LocalizerTest, ALaneOffsetOnASpanSetsTheOffsetAndMovesMapToOdomSideways)
{
  RouteLocalizer localizer(course, one_lap);
  localizer.set_lane_spans({{"z_lane", 0.0, 6.0}});
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  const std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 1'000'000'000, 2.0, 0.0, 0.0});
  ASSERT_FALSE(localizer.progress().d_valid);  // lapsed after 1 m of travel
  ASSERT_TRUE(localizer.observe_lane({t + 1'000'000'000, 0.05, 0.0}));
  const auto progress = localizer.progress();
  EXPECT_TRUE(progress.d_valid);
  EXPECT_NEAR(progress.d_m, 0.05, 1e-9);
  EXPECT_NEAR(progress.route_s_m, 2.0, 1e-6);
  // The car is 0.05 m left of the route while odometry says it is on it: map <- odom moves left.
  ASSERT_TRUE(localizer.target_map_from_odom());
  EXPECT_NEAR(localizer.target_map_from_odom()->y, 0.05, 1e-6);
  EXPECT_NEAR(localizer.target_map_from_odom()->x, 0.0, 1e-6);
}

TEST_F(LocalizerTest, ALaneOffsetOffASpanOutOfBoundsStaleOrTooSoonIsNotUsed)
{
  RouteLocalizer localizer(course, one_lap);
  localizer.set_lane_spans({{"z_lane", 0.0, 1.5}});
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  const std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 100'000'000, 1.0, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 100'000'000, 0.20, 0.0}));   // beyond 0.15 m
  EXPECT_FALSE(localizer.observe_lane({t + 100'000'000, 0.0, 0.40}));   // beyond 0.35 rad
  EXPECT_FALSE(localizer.observe_lane({t - 200'000'000, 0.05, 0.0}));   // 0.3 s old
  EXPECT_TRUE(localizer.observe_lane({t + 100'000'000, 0.05, 0.0}));
  localizer.update_odometry({t + 200'000'000, 1.05, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 200'000'000, 0.04, 0.0}));   // 0.05 m since the last
  localizer.update_odometry({t + 300'000'000, 1.12, 0.0, 0.0});
  EXPECT_TRUE(localizer.observe_lane({t + 300'000'000, 0.04, 0.0}));
  localizer.update_odometry({t + 400'000'000, 2.0, 0.0, 0.0});
  EXPECT_FALSE(localizer.observe_lane({t + 400'000'000, 0.04, 0.0}));   // past the span
  localizer.set_frozen(true);
  localizer.set_lane_spans({{"z_lane", 0.0, 6.0}});
  EXPECT_FALSE(localizer.observe_lane({t + 400'000'000, 0.04, 0.0}));   // frozen
}

TEST_F(LocalizerTest, AStartOffTheRouteOrFacingTheWrongWayIsRefused)
{
  RouteLocalizer localizer(course, one_lap);
  EXPECT_NE(localizer.start(*course->find_start("start_sideways")), "");
  EXPECT_EQ(localizer.progress().status, Status::Uninitialised);
  EXPECT_NE(localizer.start(*course->find_start("start_backwards")), "");
  EXPECT_EQ(localizer.progress().status, Status::Uninitialised);
  EXPECT_EQ(localizer.start(*course->find_start("start")), "");
  EXPECT_EQ(localizer.progress().status, Status::Acquiring);
  EXPECT_NEAR(localizer.progress().route_s_m, 0.0, 0.01);
  EXPECT_EQ(localizer.progress().edge, 1);
}

TEST_F(LocalizerTest, WithoutADeclaredStartNothingIsEstimated)
{
  RouteLocalizer localizer(course, one_lap);
  localizer.update_odometry({1, 0, 0, 0});
  LandmarkObservation observation;
  observation.landmark_id = "sl_1";
  observation.crossed = true;
  EXPECT_EQ(localizer.snap(observation).outcome, SnapOutcome::Ignored);
  EXPECT_FALSE(localizer.map_from_odom());
  EXPECT_EQ(localizer.progress().status, Status::Uninitialised);
}

TEST_F(LocalizerTest, PerfectOdometryTracksTheRouteWithoutDrift)
{
  Driver driver(course, one_lap);
  const auto result = driver.run({}, "start");
  EXPECT_LT(result.max_between, 0.03);
  EXPECT_EQ(result.rejected, 0);
  EXPECT_GE(result.accepted, 4);
}

TEST_F(LocalizerTest, OdometryDriftAndScaleErrorStayWithinTheBoundsAcrossStraightsAndCorners)
{
  // 4 % long odometry, a 13 % shortfall in tight turns, a gyro 6.5 % low with a bias.
  Scenario scenario;
  scenario.scale = 1.04;
  scenario.curve_shortfall = 0.13;
  scenario.yaw_scale = 0.935;
  scenario.yaw_bias = 0.002;
  Driver driver(course, one_lap);
  const auto result = driver.run(scenario, "start");
  EXPECT_LE(result.max_after_snap, 0.15);
  EXPECT_LE(result.max_between, 0.30);
  EXPECT_EQ(result.rejected, 0);
  EXPECT_EQ(result.last_status, Status::Localised);
}

TEST_F(LocalizerTest, WithoutSnapsTheErrorWouldExceedTheBoundSoTheSnapsDoTheWork)
{
  Scenario scenario;
  scenario.scale = 1.06;
  scenario.s_end = 20.0;
  Driver driver(course, one_lap);
  // Same drive, every event lost: the odometry's own error is what the snaps remove.
  scenario.dropout = 1.0;
  const auto result = driver.run(scenario, "start");
  EXPECT_GT(std::fabs(result.final_error), 1.0);
  EXPECT_EQ(result.accepted, 0);
}

TEST_F(LocalizerTest, NoiseLatencyAndDroppedEventsKeepTheBounds)
{
  Scenario scenario;
  scenario.scale = 0.97;
  scenario.curve_shortfall = 0.13;
  scenario.yaw_scale = 0.935;
  scenario.yaw_bias = 0.002;
  scenario.snap_noise_m = 0.02;
  scenario.latency_s = 0.15;
  scenario.dropout = 0.3;
  for (std::uint32_t seed = 1; seed <= 12; ++seed) {
    scenario.seed = seed;
    Driver driver(course, two_laps);
    const auto result = driver.run(scenario, "start");
    // Signs and bays count for less (beside_lane_sigma_m), so a snap on one leaves a little more
    // of the error than a line across the lane does.
    EXPECT_LE(result.max_after_snap, 0.20) << "seed " << seed;
    // Dropped events lengthen the gaps (up to a few landmarks in a row), so the between-snap
    // bound is the looser one the odometry alone allows over those gaps.
    EXPECT_LE(result.max_between, 0.8) << "seed " << seed;
    EXPECT_EQ(result.rejected, 0) << "seed " << seed;
  }
}

TEST_F(LocalizerTest, ALateReportIsAppliedAtItsOwnTime)
{
  // The report is 0.5 s old when it arrives. The car moved 0.1 m since; the correction must be
  // measured against where the car was then.
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.scale = 1.05;
  scenario.latency_s = 0.5;
  const auto result = driver.run(scenario, "start");
  // Late or not, the error left after a snap stays near what the sign snaps (beside_lane_sigma_m) leave.
  EXPECT_LE(result.max_after_snap, 0.20);
  EXPECT_EQ(result.rejected, 0);
}

TEST_F(LocalizerTest, ALandmarkSeenAheadRoundABendIsIgnoredAndOneSeenOnTheStraightIsUsed)
{
  // sign_2 stands 3 m along edge 2, after the 90 degree corner at 8 m. Seen from 6.5 m (before the
  // corner) its straight distance cuts the corner, so the sighting is ignored with a reason; seen from
  // the straight after the corner it is used. Both reports carry a 0.2 m error.
  const double sign_s = RouteLocalizer(course, one_lap).landmarks().find("sign_2")->s_m.at(0);
  auto sight = [&](double travelled) {
      RouteLocalizer localizer(course, one_lap);
      EXPECT_EQ(localizer.start(*course->find_start("start")), "");
      const std::int64_t t = 1'000'000'000;
      localizer.update_odometry({t, 0.0, 0.0, 0.0});
      localizer.update_odometry({t + 1'000'000'000, travelled, 0.0, 0.0});
      LandmarkObservation o;
      o.stamp_ns = t + 1'000'000'000;
      o.landmark_id = "sign_2";
      o.ahead_valid = true;
      o.ahead_m = sign_s - travelled - 0.2;
      o.ahead_variance_m2 = 0.02 * 0.02;
      return localizer.snap(o);
    };
  const auto round_the_bend = sight(6.5);
  EXPECT_EQ(round_the_bend.outcome, SnapOutcome::Ignored);
  EXPECT_NE(round_the_bend.detail.find("bends"), std::string::npos);
  EXPECT_EQ(sight(sign_s - 0.8).outcome, SnapOutcome::Accepted);
}

TEST_F(LocalizerTest, AnImplausibleSnapIsRejectedAndRecordedAndTheEstimateStays)
{
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.s_end = 4.5;
  driver.run(scenario, "start");  // past sl_1, accepted
  const auto before = driver.localizer.progress();
  ASSERT_GE(before.snaps_accepted, 1);
  LandmarkObservation outlier;
  outlier.stamp_ns = before.stamp_ns;
  outlier.landmark_id = "sign_2";  // 12 m ahead of the car: a mistaken association
  outlier.crossed = true;
  const auto record = driver.localizer.snap(outlier);
  EXPECT_EQ(record.outcome, SnapOutcome::Rejected);
  EXPECT_GT(std::fabs(record.innovation_m), record.gate_m);
  EXPECT_NE(record.detail.find("rejected"), std::string::npos);
  const auto after = driver.localizer.progress();
  EXPECT_DOUBLE_EQ(after.route_s_m, before.route_s_m);
  EXPECT_EQ(after.snaps_rejected, 1);
  EXPECT_NE(after.status, Status::Lost);  // one outlier after an accepted snap is not a lost car
  EXPECT_NE(after.reason.find("rejected"), std::string::npos);
  EXPECT_EQ(driver.localizer.records().back().outcome, SnapOutcome::Rejected);
}

TEST_F(LocalizerTest, AWrongStartShowsAsARejectedFirstSnapAndALostStatusNotAJump)
{
  // The car is at the route start, but the declared start is 5 m along (N1 minus 3 m).
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.s_end = 4.3;  // drives past the first landmark, sl_1 at 4.0 m
  const auto result = driver.run(scenario, "start_ahead");
  EXPECT_EQ(result.accepted, 0);
  EXPECT_EQ(result.rejected, 1);
  const auto progress = driver.localizer.progress();
  EXPECT_EQ(progress.status, Status::Lost);
  EXPECT_NE(progress.reason.find("rejected"), std::string::npos);
  EXPECT_EQ(progress.correction_stamp_ns, 0);  // nothing was ever applied
  // The estimate moved only by odometry: declared 5 m + 4.3 m driven, not snapped to the line.
  EXPECT_NEAR(progress.route_s_m, 5.0 + 4.3, 0.1);
}

TEST_F(LocalizerTest, RepeatedRejectionsMakeTheCarLostAndAnInlierRecovers)
{
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.s_end = 4.5;
  driver.run(scenario, "start");
  const auto stamp = driver.localizer.progress().stamp_ns;
  LandmarkObservation outlier;
  outlier.stamp_ns = stamp;
  outlier.landmark_id = "sign_4";
  outlier.crossed = true;
  for (int i = 0; i < 3; ++i) {
    EXPECT_EQ(driver.localizer.snap(outlier).outcome, SnapOutcome::Rejected);
  }
  EXPECT_EQ(driver.localizer.progress().status, Status::Lost);
  EXPECT_EQ(driver.localizer.progress().snaps_rejected, 3);
  LandmarkObservation good;
  good.stamp_ns = stamp;
  good.landmark_id = "sl_1";  // the car is 0.5 m past the line
  good.ahead_valid = true;
  good.ahead_m = -0.5;
  EXPECT_EQ(driver.localizer.snap(good).outcome, SnapOutcome::Accepted);
  EXPECT_EQ(driver.localizer.progress().status, Status::Localised);
}

TEST_F(LocalizerTest, UnusableReportsAreIgnoredWithAReasonAndCountedNowhere)
{
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.s_end = 1.0;
  driver.run(scenario, "start");
  const auto stamp = driver.localizer.progress().stamp_ns;
  auto report = [&](const std::string & id, bool valid = true, bool crossed = true) {
      LandmarkObservation o;
      o.stamp_ns = stamp;
      o.landmark_id = id;
      o.valid = valid;
      o.crossed = crossed;
      return driver.localizer.snap(o);
    };
  EXPECT_EQ(report("").outcome, SnapOutcome::Ignored);
  EXPECT_EQ(report("not_in_overlay").outcome, SnapOutcome::Ignored);
  EXPECT_EQ(report("sl_1", false).outcome, SnapOutcome::Ignored);
  EXPECT_EQ(report("sl_1", true, false).outcome, SnapOutcome::Ignored);  // no distance at all
  driver.localizer.set_frozen(true);
  const auto frozen = report("sl_1");
  EXPECT_EQ(frozen.outcome, SnapOutcome::Ignored);
  EXPECT_NE(frozen.detail.find("frozen"), std::string::npos);
  EXPECT_TRUE(driver.localizer.progress().frozen);
  EXPECT_EQ(driver.localizer.progress().snaps_rejected, 0);
}

TEST_F(LocalizerTest, ALandmarkOffTheRouteIsIgnored)
{
  const auto short_route = route_of(*course, {1});
  RouteLocalizer localizer(course, short_route);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  localizer.update_odometry({1'000'000'000, 0, 0, 0});
  LandmarkObservation o;
  o.stamp_ns = 1'000'000'000;
  o.landmark_id = "sign_2";  // on edge 2, which this route does not drive
  o.crossed = true;
  const auto record = localizer.snap(o);
  EXPECT_EQ(record.outcome, SnapOutcome::Ignored);
  EXPECT_NE(record.detail.find("not on this route"), std::string::npos);
}

TEST_F(LocalizerTest, EdgeAndRouteDistanceAgreeAndTheEdgeChangesAtTheCorners)
{
  RouteLocalizer localizer(course, one_lap);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  std::int64_t t = 1'000'000'000;
  double x = 0.0;
  localizer.update_odometry({t, x, 0.0, 0.0});
  std::vector<uamc_course::EdgeId> seen;
  while (x < 7.9) {  // straight along the first edge (the corner at N1 begins within it)
    x += 0.05;
    t += 100'000'000;
    localizer.update_odometry({t, x, 0.0, 0.0});
    const auto progress = localizer.progress();
    if (seen.empty() || seen.back() != progress.edge) {seen.push_back(progress.edge);}
    const auto expected = one_lap->edge_offset_of_s(progress.route_s_m);
    ASSERT_TRUE(expected);
    EXPECT_EQ(progress.edge, expected->first);
    EXPECT_NEAR(progress.edge_s_m, expected->second, 1e-9);
  }
  EXPECT_EQ(seen, (std::vector<uamc_course::EdgeId>{1, 2}));
}

TEST_F(LocalizerTest, CorrectionAgeAndSizeAreReported)
{
  Driver driver(course, one_lap);
  Scenario scenario;
  scenario.scale = 1.05;
  scenario.s_end = 3.0;
  driver.run(scenario, "start");
  EXPECT_EQ(driver.localizer.progress().correction_stamp_ns, 0);
  EXPECT_EQ(driver.localizer.progress().correction_landmark_id, "");
  scenario.s_end = 4.3;
  Driver second(course, one_lap);
  second.run(scenario, "start");
  const auto first = second.localizer.progress();
  ASSERT_GT(first.correction_stamp_ns, 0);
  EXPECT_EQ(first.correction_landmark_id, "sl_1");
  EXPECT_GT(first.correction_size_m, 0.05);  // 5 % of 4 m, minus the start's own 5 cm
  EXPECT_NEAR(first.correction_age_s, 0.3 / 0.2 - 0.1, 0.2);  // 0.3 m past the line at 0.2 m/s
  // The age grows with odometry afterwards.
  std::int64_t t = first.stamp_ns;
  second.localizer.update_odometry({t + 1'000'000'000, 6.0, 0.0, 0.0});
  EXPECT_NEAR(second.localizer.progress().correction_age_s, first.correction_age_s + 1.0, 1e-6);
}

TEST_F(LocalizerTest, UncertaintyGrowsWithDistanceAndTheStatusFallsBackToDeadReckoning)
{
  Driver driver(course, two_laps);
  Scenario scenario;
  scenario.s_end = 4.3;
  driver.run(scenario, "start");
  const auto corrected = driver.localizer.progress();
  EXPECT_EQ(corrected.status, Status::Localised);
  // Drive on, every later event lost.
  Scenario blind;
  blind.dropout = 1.0;
  RouteLocalizer localizer(course, two_laps);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  double x = 0.0;
  double earlier = localizer.progress().s_variance_m2;
  while (x < 12.0) {
    x += 0.05;
    t += 100'000'000;
    localizer.update_odometry({t, x, 0.0, 0.0});
  }
  EXPECT_GT(localizer.progress().s_variance_m2, earlier);
  EXPECT_EQ(localizer.progress().status, Status::Acquiring);  // never confirmed by a landmark
  EXPECT_FALSE(localizer.progress().d_valid);  // the start's lateral offset lapsed with travel
}

TEST_F(LocalizerTest, AStopLineAlsoFixesTheOffsetAndHeadingForAShortWhile)
{
  RouteLocalizer localizer(course, one_lap);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  // The car crosses the stop line (at 4.0 m) 4.1 m along, 0.05 m left of the route and turned
  // 0.1 rad left of the route heading: the landmark is 0.05 m to its right and turned 0.1 rad
  // the other way.
  std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 1'000'000'000, 4.1, 0.0, 0.0});
  const double psi = 0.1;
  const double d = 0.05;
  // The landmark in the body frame: from the car, 0.1 m back along the route and d to the right.
  const double dx = -0.1;
  const double dy = -d;
  LandmarkObservation o;
  o.stamp_ns = t + 1'000'000'000;
  o.landmark_id = "sl_1";
  o.crossed = false;
  o.ahead_valid = true;
  o.ahead_m = std::cos(psi) * dx + std::sin(psi) * dy;
  o.lateral_m = -std::sin(psi) * dx + std::cos(psi) * dy;
  o.yaw_rad = -psi;
  o.ahead_variance_m2 = 0.02 * 0.02;
  ASSERT_EQ(localizer.snap(o).outcome, SnapOutcome::Accepted);
  const auto progress = localizer.progress();
  EXPECT_TRUE(progress.d_valid);
  EXPECT_TRUE(progress.psi_valid);
  EXPECT_NEAR(progress.d_m, d, 0.01);
  EXPECT_NEAR(progress.psi_rad, psi, 0.01);
  EXPECT_NEAR(progress.route_s_m, 4.1, 0.03);
  // The offset and heading lapse after the configured travel.
  localizer.update_odometry({t + 2'000'000'000, 5.5, 0.0, 0.0});
  EXPECT_FALSE(localizer.progress().d_valid);
  EXPECT_FALSE(localizer.progress().psi_valid);
}

TEST_F(LocalizerTest, ABaySnapOffTheLaneCorrectsTheRoutePositionButNotTheCarsOffsetOrHeading)
{
  // T12 obstruction: during a bypass the car is deliberately beside its lane and angled. A bay or
  // sign measures only the distance along the route, so its snap must not put the car back on the
  // route centre at the route's heading (that rotated the map frame by 0.18 rad in the sim).
  RouteLocalizer localizer(course, one_lap);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  std::int64_t t = 1'000'000'000;
  double x = 0.0;
  double y = 0.0;
  double yaw = 0.0;
  localizer.update_odometry({t, x, y, yaw});
  const auto step = [&](double heading) {
      yaw = heading;
      x += 0.05 * std::cos(yaw);
      y += 0.05 * std::sin(yaw);
      t += 33'000'000;
      localizer.update_odometry({t, x, y, yaw});
    };
  for (int i = 0; i < 30; ++i) {step(0.0);}  // 1.5 m straight on: the start's offset lapses
  for (int i = 1; i <= 23; ++i) {step(0.17 * i / 23.0);}  // swerve left to 0.17 rad
  ASSERT_NEAR(y, 0.10, 0.01);
  ASSERT_FALSE(localizer.progress().d_valid);
  const MapFromOdom before = *localizer.target_map_from_odom();

  // The bay seen ahead, 0.1 m nearer than the estimate says, so the snap moves `s`.
  LandmarkObservation bay;
  bay.stamp_ns = t;
  bay.landmark_id = "bay_1";
  bay.ahead_valid = true;
  bay.ahead_m = localizer.landmarks().find("bay_1")->s_m.at(0) - localizer.progress().route_s_m - 0.1;
  const auto record = localizer.snap(bay);
  ASSERT_EQ(record.outcome, SnapOutcome::Accepted);
  ASSERT_GT(std::fabs(record.applied_m), 0.005);

  const MapFromOdom after = *localizer.target_map_from_odom();
  EXPECT_NEAR(wrap_angle(after.yaw - before.yaw), 0.0, 1e-3);
  // The car in the map frame: still 0.10 m left of the route (edge 1 runs along y = 0, heading 0)
  // and turned 0.17 rad, at the corrected `s`.
  const double map_x = after.x + std::cos(after.yaw) * x - std::sin(after.yaw) * y;
  const double map_y = after.y + std::sin(after.yaw) * x + std::cos(after.yaw) * y;
  EXPECT_NEAR(map_y, y, 1e-3);
  EXPECT_NEAR(wrap_angle(after.yaw + yaw), 0.17, 1e-3);
  EXPECT_NEAR(map_x, localizer.progress().route_s_m, 1e-3);
  // The route estimate still states no measured offset: a bay does not measure one.
  EXPECT_FALSE(localizer.progress().d_valid);
}

TEST(LineHeading, ALineDrawnAtAnAngleToTheRouteGivesTheHeadingRelativeToTheRoute)
{
  // T12: on the Intermediate route `sl_junction_south` is drawn 0.054 rad off the reference path's
  // heading there. A source reports the line's yaw relative to the car (the truth observer:
  // landmark yaw minus car yaw), so a car exactly on the route, along it, must come out with no
  // heading error. Reading the report as relative to the route tilted the map frame by 0.054 rad,
  // which put the car 0.37 m off the route 7 m on.
  const std::string data = UAMC_COURSE_DATA_DIR;
  const std::shared_ptr<const CourseSnapshot> course = CourseSnapshot::build(
    uamc_course::load_graphml_file(data + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(data + "/practice_intermediate_section_overlay.yaml"));
  const auto path = uamc_course::plan_route_reference(
    *course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
  ASSERT_TRUE(path);
  const auto & landmarks = course->landmarks();
  const auto line = std::find_if(landmarks.begin(), landmarks.end(),
      [](const auto & landmark) {return landmark.id == "sl_junction_south";});
  ASSERT_NE(line, landmarks.end());
  RouteLocalizer localizer(course, path);
  ASSERT_EQ(localizer.start(*course->find_start("start_route")), "");
  const double s0 = localizer.progress().route_s_m;
  const double s_line = localizer.landmarks().find("sl_junction_south")->s_m.at(0);
  const auto car = path->at(s_line + 0.05);
  ASSERT_GT(std::fabs(wrap_angle(line->yaw_rad - car.yaw)), 0.03);  // the case this test is about
  std::int64_t t = 1'000'000'000;
  localizer.update_odometry({t, 0.0, 0.0, 0.0});
  localizer.update_odometry({t + 1'000'000'000, s_line + 0.05 - s0, 0.0, 0.0});
  // The line's point in the car's frame, and its yaw relative to the car.
  const double dx = line->x - car.x;
  const double dy = line->y - car.y;
  LandmarkObservation o;
  o.stamp_ns = t + 1'000'000'000;
  o.landmark_id = "sl_junction_south";
  o.crossed = true;
  o.ahead_valid = true;
  o.ahead_m = std::cos(car.yaw) * dx + std::sin(car.yaw) * dy;
  o.lateral_m = -std::sin(car.yaw) * dx + std::cos(car.yaw) * dy;
  o.yaw_rad = wrap_angle(line->yaw_rad - car.yaw);
  o.ahead_variance_m2 = 0.02 * 0.02;
  ASSERT_EQ(localizer.snap(o).outcome, SnapOutcome::Accepted);
  const auto progress = localizer.progress();
  ASSERT_TRUE(progress.psi_valid);
  // Within 0.01 rad: the straight odometry above leaves the estimate a centimetre or so off along
  // this curving stretch, where the route's heading turns about 0.8 rad per metre.
  EXPECT_NEAR(progress.psi_rad, 0.0, 0.01);
  EXPECT_NEAR(progress.d_m, 0.0, 0.01);
}

TEST_F(LocalizerTest, ARouteThatDrivesAnEdgeTwiceUsesThePassNearestTheEstimate)
{
  Driver driver(course, two_laps);
  Scenario scenario;
  scenario.scale = 1.03;
  scenario.s_start = 0.0;
  const auto result = driver.run(scenario, "start");
  EXPECT_EQ(result.rejected, 0);
  EXPECT_LE(result.max_after_snap, 0.15);
  // 2 laps of 5 landmarks each, every one used.
  EXPECT_EQ(result.accepted, 10);
  EXPECT_NEAR(driver.localizer.progress().route_s_m, two_laps->length() - 0.05, 0.15);
}

TEST_F(LocalizerTest, MapFromOdomPutsTheCarOnTheRouteAtItsEstimate)
{
  RouteLocalizer localizer(course, one_lap);
  EXPECT_FALSE(localizer.map_from_odom());
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  // Odometry starts in an arbitrary pose.
  localizer.update_odometry({1'000'000'000, 3.0, -2.0, 0.4});
  const auto transform = localizer.map_from_odom();
  ASSERT_TRUE(transform);
  const double mx = transform->x + std::cos(transform->yaw) * 3.0 - std::sin(transform->yaw) * -2.0;
  const double my = transform->y + std::sin(transform->yaw) * 3.0 + std::cos(transform->yaw) * -2.0;
  const double myaw = wrap_angle(transform->yaw + 0.4);
  const auto point = one_lap->at(localizer.progress().route_s_m);
  EXPECT_NEAR(mx, point.x, 1e-9);
  EXPECT_NEAR(my, point.y + localizer.progress().d_m, 1e-9);
  EXPECT_NEAR(myaw, point.yaw + localizer.progress().psi_rad, 1e-9);
}

TEST_F(LocalizerTest, MapFromOdomHoldsBetweenSnapsAndMovesOnlyAtAnAcceptedOne)
{
  RouteLocalizer localizer(course, one_lap);
  ASSERT_EQ(localizer.start(*course->find_start("start")), "");
  std::int64_t stamp = 1'000'000'000;
  const auto feed = [&](double travelled, double yaw) {
      stamp += 33'000'000;
      localizer.update_odometry({stamp, 10.0 + travelled, 5.0, yaw});
    };
  feed(0.0, 0.0);
  const auto held = localizer.map_from_odom();
  ASSERT_TRUE(held);
  // 3.8 m of odometry with the heading wobbling by up to 0.2 rad: the lane keeper's wobble is the
  // car's, not a correction of the map frame.
  for (int i = 1; i <= 115; ++i) {
    feed(0.033 * i, 0.2 * std::sin(0.4 * i));
    const auto now = localizer.map_from_odom();
    ASSERT_TRUE(now);
    EXPECT_DOUBLE_EQ(now->x, held->x);
    EXPECT_DOUBLE_EQ(now->y, held->y);
    EXPECT_DOUBLE_EQ(now->yaw, held->yaw);
  }
  // A rejected snap (a landmark seven metres away) leaves it alone.
  LandmarkObservation far;
  far.stamp_ns = stamp;
  far.landmark_id = "sign_2";
  far.crossed = true;
  EXPECT_EQ(localizer.snap(far).outcome, SnapOutcome::Rejected);
  EXPECT_DOUBLE_EQ(localizer.map_from_odom()->x, held->x);
  EXPECT_DOUBLE_EQ(localizer.map_from_odom()->yaw, held->yaw);
  // An accepted one moves the target, and the car's estimated pose is then on the route at the
  // new `s` (the published transform blends to it: see the blend tests below).
  LandmarkObservation line;
  line.stamp_ns = stamp;
  line.landmark_id = "sl_1";
  line.crossed = true;
  ASSERT_EQ(localizer.snap(line).outcome, SnapOutcome::Accepted);
  const auto moved = localizer.target_map_from_odom();
  ASSERT_TRUE(moved);
  EXPECT_GT(std::fabs(moved->x - held->x) + std::fabs(moved->yaw - held->yaw), 0.05);
  const auto point = one_lap->at(localizer.progress().route_s_m);
  EXPECT_NEAR(moved->x + std::cos(moved->yaw) * 13.795 - std::sin(moved->yaw) * 5.0, point.x, 1e-9);
}

// D3 correction smoothing: the published map -> odom blends to an accepted snap's target over a
// travel distance; the route estimate itself jumps at once.
class BlendTest : public LocalizerTest
{
protected:
  static constexpr double kBlend = 0.4;

  void SetUp() override
  {
    LocalizerTest::SetUp();
    LocalizerConfig config;
    config.correction_blend_m = kBlend;
    localizer = std::make_unique<RouteLocalizer>(course, one_lap, config);
    begin();
  }

  void begin()
  {
    ASSERT_EQ(localizer->start(*course->find_start("start")), "");
    travelled = 0.0;
    stamp = 1'000'000'000;
    localizer->update_odometry({stamp, 10.0, 5.0, 0.0});
  }

  /// Drive straight on in odometry by `distance` metres in steps of at most 0.05 m.
  void drive(double distance)
  {
    const double sign = distance < 0.0 ? -1.0 : 1.0;
    for (double left = std::fabs(distance); left > 1e-12;) {
      const double step = std::min(0.05, left);
      left -= step;
      travelled += sign * step;
      stamp += 33'000'000;
      localizer->update_odometry({stamp, 10.0 + travelled, 5.0, 0.0});
    }
  }

  SnapOutcome snap_line(double ahead = 0.0, bool crossed = true)
  {
    LandmarkObservation line;
    line.stamp_ns = stamp;
    line.landmark_id = "sl_1";
    line.crossed = crossed;
    line.ahead_valid = !crossed;
    line.ahead_m = ahead;
    line.ahead_variance_m2 = 1e-6;
    return localizer->snap(line).outcome;
  }

  static double distance_between(const MapFromOdom & a, const MapFromOdom & b)
  {
    return std::hypot(a.x - b.x, a.y - b.y) + std::fabs(wrap_angle(a.yaw - b.yaw));
  }

  std::unique_ptr<RouteLocalizer> localizer;
  double travelled = 0.0;
  std::int64_t stamp = 0;
};

TEST_F(BlendTest, ASnapIsSpreadOverTheBlendDistanceOfOdometryTravel)
{
  drive(3.8);
  const MapFromOdom held = *localizer->map_from_odom();
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  const MapFromOdom target = *localizer->target_map_from_odom();
  ASSERT_GT(distance_between(held, target), 0.05);
  // At the snap the published frame has not moved.
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, held.x);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->y, held.y);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->yaw, held.yaw);
  double largest_step = 0.0;
  MapFromOdom previous = held;
  for (int i = 1; i <= 8; ++i) {
    drive(0.05);
    const MapFromOdom now = *localizer->map_from_odom();
    const double f = i * 0.05 / kBlend;
    EXPECT_NEAR(now.x, held.x + f * (target.x - held.x), 1e-9) << i;
    EXPECT_NEAR(now.y, held.y + f * (target.y - held.y), 1e-9) << i;
    EXPECT_NEAR(now.yaw, wrap_angle(held.yaw + f * wrap_angle(target.yaw - held.yaw)), 1e-9) << i;
    largest_step = std::max(largest_step, distance_between(now, previous));
    previous = now;
  }
  // The whole correction is done after the blend distance; it neither overshoots nor keeps moving.
  EXPECT_NEAR(previous.x, target.x, 1e-9);
  EXPECT_NEAR(previous.yaw, target.yaw, 1e-9);
  drive(0.5);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, target.x);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->yaw, target.yaw);
  // One tick moves it by at most the share of the correction one 0.05 m tick covers.
  EXPECT_LE(largest_step, distance_between(held, target) * 0.05 / kBlend + 1e-9);
}

TEST_F(BlendTest, AStoppedCarKeepsTheBlendPaused)
{
  drive(3.8);
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  drive(0.1);
  const MapFromOdom midway = *localizer->map_from_odom();
  // Time passes, odometry reports the same pose: nothing moves.
  for (int i = 0; i < 100; ++i) {
    stamp += 33'000'000;
    localizer->update_odometry({stamp, 10.0 + travelled, 5.0, 0.0});
  }
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, midway.x);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->y, midway.y);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->yaw, midway.yaw);
  // It resumes with the distance: 0.1 m done, 0.3 m to go.
  drive(0.3);
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), *localizer->target_map_from_odom()), 0.0, 1e-9);
}

TEST_F(BlendTest, ASnapDuringABlendRestartsFromTheCurrentValueAndNeverStacks)
{
  drive(3.8);
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  const MapFromOdom first_target = *localizer->target_map_from_odom();
  drive(0.2);
  const MapFromOdom midway = *localizer->map_from_odom();
  // A second report (the line is at the rear axle, though the estimate is 0.18 m past it) moves the target again.
  ASSERT_EQ(snap_line(0.0, false), SnapOutcome::Accepted);
  const MapFromOdom second_target = *localizer->target_map_from_odom();
  ASSERT_GT(distance_between(first_target, second_target), 0.05);
  // The published value is continuous at the second snap...
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, midway.x);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->yaw, midway.yaw);
  // ... and reaches the new target after one blend distance from the second snap, not before.
  drive(0.2);
  const MapFromOdom half = *localizer->map_from_odom();
  EXPECT_NEAR(half.x, midway.x + 0.5 * (second_target.x - midway.x), 1e-9);
  EXPECT_GT(distance_between(half, second_target), 0.01);
  drive(0.2);
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), second_target), 0.0, 1e-9);
}

TEST_F(BlendTest, WithoutASnapNothingMovesAndARejectedSnapChangesNothing)
{
  const MapFromOdom held = *localizer->map_from_odom();
  drive(3.0);
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), held), 0.0, 1e-12);
  EXPECT_NEAR(distance_between(*localizer->target_map_from_odom(), held), 0.0, 1e-12);
  // A landmark 7 m away is beyond the gate.
  LandmarkObservation far;
  far.stamp_ns = stamp;
  far.landmark_id = "sign_2";
  far.crossed = true;
  ASSERT_EQ(localizer->snap(far).outcome, SnapOutcome::Rejected);
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), held), 0.0, 1e-12);
  EXPECT_NEAR(distance_between(*localizer->target_map_from_odom(), held), 0.0, 1e-12);
  // A rejection in the middle of a blend neither restarts nor stalls it.
  drive(0.8);
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  const MapFromOdom target = *localizer->target_map_from_odom();
  drive(0.1);
  const MapFromOdom midway = *localizer->map_from_odom();
  far.stamp_ns = stamp;
  ASSERT_EQ(localizer->snap(far).outcome, SnapOutcome::Rejected);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, midway.x);
  EXPECT_NEAR(distance_between(*localizer->target_map_from_odom(), target), 0.0, 1e-12);
  drive(0.3);
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), target), 0.0, 1e-9);
}

TEST_F(BlendTest, AReInitialisationAtArmResetsTheBlend)
{
  drive(3.8);
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  drive(0.1);
  ASSERT_GT(distance_between(*localizer->map_from_odom(), *localizer->target_map_from_odom()), 0.01);
  // A new run: the old blend is gone with the old estimate.
  ASSERT_EQ(localizer->start(*course->find_start("start")), "");
  EXPECT_FALSE(localizer->map_from_odom());
  EXPECT_FALSE(localizer->target_map_from_odom());
  stamp += 33'000'000;
  localizer->update_odometry({stamp, 20.0, -4.0, 1.0});
  ASSERT_TRUE(localizer->map_from_odom());
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), *localizer->target_map_from_odom()), 0.0, 1e-12);
  // And it stays: the odometry that follows does not blend from the previous run's value.
  const MapFromOdom fresh = *localizer->map_from_odom();
  stamp += 33'000'000;
  localizer->update_odometry({stamp, 20.2, -4.0, 1.0});
  EXPECT_NEAR(distance_between(*localizer->map_from_odom(), fresh), 0.0, 1e-12);
}

TEST_F(BlendTest, TheRouteEstimateJumpsAtOnceWhileTheFrameBlends)
{
  drive(3.8);
  const double before = localizer->progress().route_s_m;
  const MapFromOdom held = *localizer->map_from_odom();
  ASSERT_EQ(snap_line(), SnapOutcome::Accepted);
  const auto progress = localizer->progress();
  // s is on the line (4.0 m) at once: holds and stop lines use the best estimate.
  EXPECT_NEAR(progress.route_s_m, 4.0, 0.01);
  EXPECT_GT(progress.route_s_m - before, 0.1);
  EXPECT_DOUBLE_EQ(localizer->map_from_odom()->x, held.x);
  // Mid-blend the frame has moved only part of the way.
  drive(0.1);
  const double share = distance_between(*localizer->map_from_odom(), held) /
    distance_between(*localizer->target_map_from_odom(), held);
  EXPECT_NEAR(share, 0.25, 1e-6);
}

TEST_F(BlendTest, AZeroBlendDistanceStepsAtTheSnapAsBefore)
{
  LocalizerConfig config;
  config.correction_blend_m = 0.0;
  RouteLocalizer stepping(course, one_lap, config);
  ASSERT_EQ(stepping.start(*course->find_start("start")), "");
  stepping.update_odometry({1'000'000'000, 10.0, 5.0, 0.0});
  stepping.update_odometry({1'033'000'000, 13.8, 5.0, 0.0});
  LandmarkObservation line;
  line.stamp_ns = 1'033'000'000;
  line.landmark_id = "sl_1";
  line.crossed = true;
  ASSERT_EQ(stepping.snap(line).outcome, SnapOutcome::Accepted);
  EXPECT_NEAR(distance_between(*stepping.map_from_odom(), *stepping.target_map_from_odom()), 0.0, 1e-12);
}

}  // namespace
}  // namespace uamc_localization
