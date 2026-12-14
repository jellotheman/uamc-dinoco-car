// Tests of the sim truth observer core: visibility and range geometry, noise and dropout
// statistics under a fixed seed, landmark crossing detection, the route over the real course
// and the sim-only guard.
#include <gtest/gtest.h>

#include <algorithm>
#include <cmath>
#include <fstream>
#include <map>
#include <set>
#include <sstream>

#include <yaml-cpp/yaml.h>

#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/route.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_sim/truth_observer.hpp"

using uamc_interfaces::msg::LandmarkEvent;
using namespace uamc_sim;  // NOLINT

namespace
{

constexpr double kPi = 3.14159265358979323846;

CameraModel default_camera()
{
  // profile.yaml: camera 0.23 m ahead, 0.17 m above the 0.045 m axle, 0.30 rad down, 1.5 rad wide.
  YAML::Node profile = YAML::Load(
    "{camera_x: 0.23, camera_y: 0.0, camera_z: 0.17, rear_axle_height: 0.045,"
    " camera_pitch: 0.30, camera_horizontal_fov: 1.5, camera_width: 640, camera_height: 480}");
  return camera_from_profile(profile);
}

ObserverConfig quiet()
{
  ObserverConfig config;
  config.dropout_probability = 0.0;
  config.range_sigma_m = 0.0;
  config.bearing_sigma_rad = 0.0;
  config.along_sigma_m = 0.0;
  return config;
}

// A sign 0.30 m left of the lane at x = 2, facing back at a car travelling along +x.
TruthScene sign_scene()
{
  TruthScene scene;
  scene.camera = default_camera();
  scene.signs.push_back({"sign_a", "stop", {2.0, 0.30, 0.0}});
  return scene;
}

}  // namespace

TEST(Config, DocumentedDefaultsArePinned)
{
  // README "Truth observer" and uamc_sim.truth_config.DEFAULTS carry the same numbers.
  const ObserverConfig c;
  EXPECT_EQ(c.seed, 1u);
  EXPECT_DOUBLE_EQ(c.dropout_probability, 0.02);
  EXPECT_DOUBLE_EQ(c.event_dropout_probability, 0.0);
  EXPECT_DOUBLE_EQ(c.range_sigma_m, 0.02);
  EXPECT_DOUBLE_EQ(c.bearing_sigma_rad, 0.01);
  EXPECT_DOUBLE_EQ(c.along_sigma_m, 0.02);
  EXPECT_DOUBLE_EQ(c.sign_range_m, 1.5);
  EXPECT_DOUBLE_EQ(c.signal_range_m, 2.3);
  EXPECT_DOUBLE_EQ(c.landmark_range_m, 1.5);
  EXPECT_DOUBLE_EQ(c.area_range_m, 1.5);
  EXPECT_DOUBLE_EQ(c.max_view_angle_rad, 1.309);
}

TEST(Camera, ReadsTheProfileLikeTheSimModel)
{
  const CameraModel camera = default_camera();
  EXPECT_NEAR(camera.height_m, 0.215, 1e-9);
  EXPECT_NEAR(camera.vfov_rad, 2.0 * std::atan(std::tan(0.75) * 0.75), 1e-9);
  EXPECT_NEAR(camera.vfov_rad * 180.0 / kPi, 69.9, 0.1);
}

TEST(Visibility, SignAheadInRangeIsSeen)
{
  TruthObserver observer(sign_scene(), quiet());
  const auto seen = observer.observe({1.0, 0.0, 0.0});
  ASSERT_EQ(seen.signs.size(), 1u);
  EXPECT_EQ(seen.signs[0].sign_id, "sign_a");
  EXPECT_EQ(seen.signs[0].sign_class, "stop");
  EXPECT_NEAR(seen.signs[0].range_m, std::hypot(1.0, 0.30), 1e-9);
  EXPECT_NEAR(seen.signs[0].bearing_rad, std::atan2(0.30, 1.0), 1e-9);
}

TEST(Visibility, BeyondTheConfiguredRangeIsNotSeen)
{
  TruthObserver observer(sign_scene(), quiet());
  // 1.8 m of road to the sign, more than the 1.5 m range from the lens.
  EXPECT_TRUE(observer.observe({0.2, 0.0, 0.0}).signs.empty());
  EXPECT_FALSE(observer.observe({0.6, 0.0, 0.0}).signs.empty());
}

TEST(Visibility, BehindOrBesideTheCameraIsNotSeen)
{
  TruthObserver observer(sign_scene(), quiet());
  // Past the sign: it is behind the lens.
  EXPECT_TRUE(observer.observe({2.6, 0.0, 0.0}).signs.empty());
  // S2: a sign 0.30 m to the side leaves the 86 degree field of view inside about 0.3 m.
  EXPECT_TRUE(observer.observe({1.85, 0.0, 0.0}).signs.empty());
  EXPECT_FALSE(observer.observe({1.4, 0.0, 0.0}).signs.empty());
  // Facing away from the sign.
  EXPECT_TRUE(observer.observe({1.0, 0.0, kPi}).signs.empty());
  // A sign that faces the wrong way is not seen from the lane it is not for.
  TruthScene scene = sign_scene();
  scene.signs[0].pose.yaw = kPi;
  TruthObserver other(scene, quiet());
  EXPECT_TRUE(other.observe({1.0, 0.0, 0.0}).signs.empty());
}

TEST(Visibility, AboveTheVerticalFieldIsNotSeen)
{
  // Very close, a sign 0.2 m high sits inside the tilted view; a floor point right at the
  // front bumper is below the bottom of the view.
  const CameraModel camera = default_camera();
  EXPECT_TRUE(view_of(camera, {0, 0, 0}, {0.8, 0.0, 0.2}).in_fov);
  EXPECT_FALSE(view_of(camera, {0, 0, 0}, {0.30, 0.0, 0.0}).in_fov);
  EXPECT_TRUE(view_of(camera, {0, 0, 0}, {0.6, 0.0, 0.0}).in_fov);
}

// The dataset labels' Python rule is pinned to these same numbers (test_dataset_labels.py,
// test_facing_is_measured_from_the_lens_like_the_truth_observer): the angle is the lens's, not
// base_link's, and the limit itself counts as facing.
TEST(Visibility, FacingTheCameraIsMeasuredFromTheLens)
{
  const CameraModel camera = default_camera();
  const auto car_with_lens_at = [](double degrees) {
      const double a = degrees * kPi / 180.0;
      return Pose2{-2.0 * std::cos(a) - 0.23, 2.0 * std::sin(a), 0.0};
    };
  const double limit = 75.0;
  EXPECT_TRUE(faces_camera(camera, car_with_lens_at(74.5), 0.0, 0.0, 0.0, limit * kPi / 180.0));
  EXPECT_FALSE(faces_camera(camera, car_with_lens_at(75.5), 0.0, 0.0, 0.0, limit * kPi / 180.0));
  EXPECT_TRUE(faces_camera(camera, car_with_lens_at(0.0), 0.0, 0.0, 0.0, limit * kPi / 180.0));
  EXPECT_FALSE(faces_camera(camera, car_with_lens_at(120.0), 0.0, 0.0, 0.0, limit * kPi / 180.0));
  EXPECT_TRUE(faces_camera(camera, car_with_lens_at(limit - 1e-9), 0.0, 0.0, 0.0, limit * kPi / 180.0));
}

TEST(Visibility, SignalHeadNeedsViewRangeAndFace)
{
  TruthScene scene;
  scene.camera = default_camera();
  scene.heads.push_back({"tl", {3.0, 0.30, 0.0}, {"m1", "m2"}});
  TruthObserver observer(scene, quiet());
  EXPECT_TRUE(observer.observe({0.2, 0.0, 0.0}).signal_heads.empty());  // out of range (2.57 m)
  const auto seen = observer.observe({1.5, 0.0, 0.0});
  ASSERT_EQ(seen.signal_heads.size(), 1u);
  EXPECT_EQ(seen.signal_heads[0], "tl");
  EXPECT_TRUE(observer.observe({1.5, 0.0, kPi}).signal_heads.empty());  // facing away
}

TEST(Visibility, JunctionSignalAndExitAreVisibleAtTheHeldPoseAndOnEntry)
{
  // A representative junction: stop line y=2.94, head 0.35 m forward;
  // the exit polygon is the northbound area beyond the junction.
  TruthScene scene;
  scene.camera = default_camera();
  scene.heads.push_back({"tl", {14.99, 3.29, 1.598}, {"north"}});
  scene.zones.push_back({"exit", {{15.05, 4.05, 0.0}, {15.55, 4.05, 0.0},
    {15.55, 4.50, 0.0}, {15.05, 4.50, 0.0}, {15.30, 4.275, 0.0}}});
  auto config = quiet();
  config.area_range_m = 2.5;
  TruthObserver observer(scene, config);
  const auto held = observer.observe({15.296, 2.240, 1.536});
  ASSERT_EQ(held.signal_heads.size(), 1u);
  ASSERT_EQ(held.zones.size(), 1u);
  EXPECT_DOUBLE_EQ(held.zones.front().coverage, 1.0);
  const auto entering = observer.observe({15.299, 2.640, 1.581});
  EXPECT_EQ(entering.signal_heads.size(), 1u);
}

TEST(Visibility, BayAndZoneCoverageIsTheFractionSeenAndOccupancyIsAHook)
{
  TruthScene scene;
  scene.camera = default_camera();
  BayPlacement bay;
  bay.id = "bay_x";
  bay.centre = {1.2, 0.0, 0.0};
  bay.samples = {{1.2, 0.0, 0.0}, {0.9, -0.1, 0.0}, {1.5, -0.1, 0.0}, {1.5, 0.1, 0.0}, {0.9, 0.1, 0.0}};
  scene.bays.push_back(bay);
  scene.zones.push_back({"zone_x", {{1.0, -0.1, 0.0}, {1.4, -0.1, 0.0}, {1.2, 0.0, 0.0}}});
  ObserverConfig config = quiet();
  {
    TruthObserver observer(scene, config);
    const auto seen = observer.observe({0.0, 0.0, 0.0});
    ASSERT_EQ(seen.bays.size(), 1u);
    EXPECT_FALSE(seen.bays[0].occupied);  // nothing placed yet: FREE
    EXPECT_GT(seen.bays[0].coverage, 0.0);
    EXPECT_NEAR(seen.bays[0].relative.x, 1.2, 1e-9);
    ASSERT_EQ(seen.zones.size(), 1u);
    EXPECT_FALSE(seen.zones[0].occupied);
    // Far away: not observed at all, not reported free.
    EXPECT_TRUE(observer.observe({-5.0, 0.0, 0.0}).bays.empty());
  }
  config.occupied_bays = {"bay_x"};
  config.occupied_zones = {"zone_x"};
  TruthObserver observer(scene, config);
  const auto seen = observer.observe({0.0, 0.0, 0.0});
  EXPECT_TRUE(seen.bays.at(0).occupied);
  EXPECT_TRUE(seen.zones.at(0).occupied);
}

TEST(Visibility, AScheduledZoneIsOccupiedUntilItsTimeThenClear)
{
  TruthScene scene;
  scene.camera = default_camera();
  scene.zones.push_back({"zone_x", {{1.0, -0.1, 0.0}, {1.4, -0.1, 0.0}, {1.2, 0.0, 0.0}}});
  scene.zones.push_back({"zone_y", {{1.0, 0.1, 0.0}, {1.4, 0.1, 0.0}, {1.2, 0.0, 0.0}}});
  ObserverConfig config = quiet();
  config.occupied_zones_until_s = {{"zone_x", 40.0}};
  TruthObserver observer(scene, config);
  const auto before = observer.observe({0.0, 0.0, 0.0}, 39.9);
  ASSERT_EQ(before.zones.size(), 2u);
  EXPECT_TRUE(before.zones[0].occupied);
  EXPECT_FALSE(before.zones[1].occupied);
  const auto after = observer.observe({0.0, 0.0, 0.0}, 40.0);
  EXPECT_FALSE(after.zones[0].occupied);
  // Without a time the schedule is not consulted past the first tick: time defaults to zero.
  EXPECT_TRUE(observer.observe({0.0, 0.0, 0.0}).zones[0].occupied);
}

TEST(Visibility, AZoneOccupiedFromATimeIsClearBeforeItAndOccupiedAfterUntilItsEnd)
{
  TruthScene scene;
  scene.camera = default_camera();
  scene.zones.push_back({"zone_x", {{1.0, -0.1, 0.0}, {1.4, -0.1, 0.0}, {1.2, 0.0, 0.0}}});
  scene.zones.push_back({"zone_y", {{1.0, 0.1, 0.0}, {1.4, 0.1, 0.0}, {1.2, 0.0, 0.0}}});
  ObserverConfig config = quiet();
  config.occupied_zones_from_s = {{"zone_x", {30.0, 50.0}}, {"zone_y", {30.0, -1.0}}};
  TruthObserver observer(scene, config);
  const auto at = [&](double t) {return observer.observe({0.0, 0.0, 0.0}, t);};
  EXPECT_FALSE(at(29.9).zones[0].occupied);
  EXPECT_FALSE(at(29.9).zones[1].occupied);
  EXPECT_TRUE(at(30.0).zones[0].occupied);
  EXPECT_TRUE(at(49.9).zones[0].occupied);
  EXPECT_FALSE(at(50.0).zones[0].occupied);   // a window: it leaves again
  EXPECT_TRUE(at(500.0).zones[1].occupied);   // no end: it stays
}

TEST(Noise, SameSeedGivesTheSameDraws)
{
  NoiseModel a(7);
  NoiseModel b(7);
  NoiseModel c(8);
  bool differs = false;
  for (int i = 0; i < 50; ++i) {
    const double x = a.gaussian(0.1);
    EXPECT_EQ(x, b.gaussian(0.1));
    differs = differs || x != c.gaussian(0.1);
  }
  EXPECT_TRUE(differs);
}

TEST(Noise, GaussianHasTheStatedMeanAndSpread)
{
  NoiseModel noise(12345);
  const int n = 20000;
  double sum = 0.0;
  double square = 0.0;
  for (int i = 0; i < n; ++i) {
    const double x = noise.gaussian(0.03);
    sum += x;
    square += x * x;
  }
  const double mean = sum / n;
  const double sd = std::sqrt(square / n - mean * mean);
  EXPECT_NEAR(mean, 0.0, 0.03 * 5.0 / std::sqrt(n));  // five standard errors
  EXPECT_NEAR(sd, 0.03, 0.03 * 0.03);                 // within 3 %
  EXPECT_EQ(noise.gaussian(0.0), 0.0);
}

TEST(Noise, DropoutRateMatchesTheProbability)
{
  NoiseModel noise(99);
  const int n = 20000;
  int dropped = 0;
  for (int i = 0; i < n; ++i) {
    dropped += noise.dropped(0.1) ? 1 : 0;
  }
  EXPECT_NEAR(static_cast<double>(dropped) / n, 0.1, 0.01);
  EXPECT_FALSE(noise.dropped(0.0));
  EXPECT_TRUE(noise.dropped(1.0));
}

TEST(Noise, ObserverRangeErrorsAndDropoutsFollowTheConfiguration)
{
  ObserverConfig config = quiet();
  config.range_sigma_m = 0.02;
  config.bearing_sigma_rad = 0.01;
  config.dropout_probability = 0.2;
  config.seed = 5;
  TruthObserver observer(sign_scene(), config);
  const double truth = std::hypot(1.0, 0.30);
  int seen = 0;
  double sum = 0.0;
  double square = 0.0;
  const int ticks = 5000;
  for (int i = 0; i < ticks; ++i) {
    const auto out = observer.observe({1.0, 0.0, 0.0});
    if (out.signs.empty()) {
      continue;
    }
    ++seen;
    const double e = out.signs[0].range_m - truth;
    sum += e;
    square += e * e;
  }
  EXPECT_NEAR(static_cast<double>(seen) / ticks, 0.8, 0.03);
  EXPECT_NEAR(sum / seen, 0.0, 0.02 * 5.0 / std::sqrt(seen));
  EXPECT_NEAR(std::sqrt(square / seen), 0.02, 0.02 * 0.05);

  // The whole run repeats from the same seed.
  TruthObserver again(sign_scene(), config);
  TruthObserver first(sign_scene(), config);
  for (int i = 0; i < 100; ++i) {
    const auto a = first.observe({1.0, 0.0, 0.0});
    const auto b = again.observe({1.0, 0.0, 0.0});
    ASSERT_EQ(a.signs.size(), b.signs.size());
    if (!a.signs.empty()) {
      EXPECT_EQ(a.signs[0].range_m, b.signs[0].range_m);
    }
  }
}

namespace
{

TruthScene line_scene()
{
  TruthScene scene;
  scene.camera = default_camera();
  Landmark line;
  line.id = "sl";
  line.kind = LandmarkEvent::KIND_STOP_LINE;
  line.pose = {1.0, 0.0, 0.0};
  line.sight = {1.0, 0.0, 0.0};
  line.lateral_limit_m = 0.30;
  line.range_m = 1.5;
  line.edge_id = "1069";
  line.route_s = {4.0};
  scene.landmarks.push_back(line);
  // A landmark with route positions needs the car's route position to pick one, so a hand-built
  // scene gets a straight route along x.
  std::vector<uamc_course::ReferencePoint> points;
  for (int i = 0; i <= 400; ++i) {
    uamc_course::ReferencePoint p;
    p.x = -2.0 + 0.02 * i;
    p.s = 0.02 * i;
    p.edge = 1069;
    points.push_back(p);
  }
  scene.route = std::make_shared<uamc_course::ArcLengthPath>(points);
  return scene;
}

struct Counts
{
  int observed = 0;
  int crossed = 0;
  double crossed_at_x = 0.0;
};

Counts drive(TruthObserver & observer, double from_x, double to_x, double y, double yaw, Counts counts = {})
{
  const double step = from_x < to_x ? 0.02 : -0.02;
  for (double x = from_x; step > 0 ? x <= to_x + 1e-9 : x >= to_x - 1e-9; x += step) {
    for (const auto & event : observer.observe({x, y, yaw}).landmarks) {
      if (event.crossed) {
        ++counts.crossed;
        counts.crossed_at_x = x;
      } else {
        ++counts.observed;
      }
    }
  }
  return counts;
}

}  // namespace

TEST(Landmarks, StopLineIsObservedThenCrossedOnceWithItsRoutePosition)
{
  TruthObserver observer(line_scene(), quiet());
  std::vector<LandmarkSeen> events;
  for (double x = -0.5; x <= 1.6; x += 0.02) {
    for (const auto & e : observer.observe({x, 0.0, 0.0}).landmarks) {
      events.push_back(e);
    }
  }
  ASSERT_EQ(events.size(), 2u);
  EXPECT_FALSE(events[0].crossed);
  EXPECT_GT(events[0].ahead_m, 0.2);
  EXPECT_TRUE(events[1].crossed);
  EXPECT_EQ(events[1].landmark_id, "sl");
  EXPECT_EQ(events[1].kind, LandmarkEvent::KIND_STOP_LINE);
  EXPECT_EQ(events[1].ahead_m, 0.0);
  EXPECT_TRUE(events[1].along_route_valid);
  EXPECT_EQ(events[1].edge_id, "1069");
  EXPECT_NEAR(events[1].s_m, 4.0, 1e-12);  // no noise configured
}

TEST(Landmarks, NewVisibilityEpochReobservesWithoutRearmingACrossing)
{
  TruthObserver observer(line_scene(), quiet());
  ASSERT_EQ(observer.observe({0.0, 0.0, 0.0}).landmarks.size(), 1u);
  EXPECT_TRUE(observer.observe({0.0, 0.0, 0.0}).landmarks.empty());
  observer.begin_visibility_epoch();
  const auto observed = observer.observe({0.0, 0.0, 0.0}).landmarks;
  ASSERT_EQ(observed.size(), 1u);
  EXPECT_FALSE(observed.front().crossed);
  EXPECT_EQ(drive(observer, 0.0, 1.02, 0.0, 0.0).crossed, 1);
  observer.begin_visibility_epoch();
  EXPECT_EQ(drive(observer, 1.02, 0.96, 0.0, 0.0).crossed, 0);
  EXPECT_EQ(drive(observer, 0.96, 1.1, 0.0, 0.0).crossed, 0);
}

TEST(Landmarks, CrossingIsDetectedWhereTheRearAxleReachesTheLine)
{
  TruthObserver observer(line_scene(), quiet());
  const Counts counts = drive(observer, 0.0, 1.5, 0.0, 0.0);
  EXPECT_EQ(counts.crossed, 1);
  EXPECT_NEAR(counts.crossed_at_x, 1.0, 0.021);
}

TEST(Landmarks, NoCrossingWhenTheFootprintMissesOrTheCarIsWrongWay)
{
  {
    TruthObserver observer(line_scene(), quiet());
    EXPECT_EQ(drive(observer, 0.0, 1.5, 0.5, 0.0).crossed, 0);  // 0.5 m to the side
  }
  {
    TruthObserver observer(line_scene(), quiet());
    EXPECT_EQ(drive(observer, 1.5, 0.0, 0.0, kPi).crossed, 0);  // against the direction
  }
  {
    TruthObserver observer(line_scene(), quiet());
    EXPECT_EQ(drive(observer, 1.2, 1.6, 0.0, 0.0).crossed, 0);  // started beyond the line
  }
}

TEST(Landmarks, JitterAtTheLineDoesNotRepeatAndReturnRearms)
{
  TruthObserver observer(line_scene(), quiet());
  Counts counts = drive(observer, 0.0, 1.02, 0.0, 0.0);
  EXPECT_EQ(counts.crossed, 1);
  // Back over the line by a few centimetres and forward again: still one crossing.
  counts = drive(observer, 1.02, 0.96, 0.0, 0.0, counts);
  counts = drive(observer, 0.96, 1.1, 0.0, 0.0, counts);
  EXPECT_EQ(counts.crossed, 1);
  // Back well before the line, then forward again (a second pass): crossed again.
  counts = drive(observer, 1.1, 0.5, 0.0, 0.0, counts);
  counts = drive(observer, 0.5, 1.3, 0.0, 0.0, counts);
  EXPECT_EQ(counts.crossed, 2);
}

TEST(Landmarks, ACoarseTeleportStepStillCrossesOnce)
{
  TruthObserver observer(line_scene(), quiet());
  int crossed = 0;
  for (double x : {0.0, 0.4, 0.8, 1.2, 1.6}) {
    for (const auto & e : observer.observe({x, 0.0, 0.0}).landmarks) {
      crossed += e.crossed ? 1 : 0;
    }
  }
  EXPECT_EQ(crossed, 1);
}

TEST(Landmarks, EventDropoutAndAlongTrackNoiseAreStated)
{
  ObserverConfig config = quiet();
  config.along_sigma_m = 0.05;
  config.event_dropout_probability = 0.25;
  config.seed = 3;
  int crossed = 0;
  double square = 0.0;
  const int passes = 2000;
  for (int i = 0; i < passes; ++i) {
    TruthScene scene = line_scene();
    config.seed = static_cast<std::uint64_t>(1000 + i);
    TruthObserver observer(scene, config);
    for (double x : {0.9, 1.1}) {
      for (const auto & e : observer.observe({x, 0.0, 0.0}).landmarks) {
        if (e.crossed) {
          ++crossed;
          square += (e.s_m - 4.0) * (e.s_m - 4.0);
        }
      }
    }
  }
  EXPECT_NEAR(static_cast<double>(crossed) / passes, 0.75, 0.04);
  EXPECT_NEAR(std::sqrt(square / crossed), 0.05, 0.05 * 0.06);
}

TEST(Landmarks, SignsAreOnlyObservedWhenFacingTheCar)
{
  TruthScene scene = sign_scene();
  Landmark sign;
  sign.id = "sign_a";
  sign.kind = LandmarkEvent::KIND_SIGN;
  sign.pose = {2.0, 0.30, 0.0};
  sign.sight = {2.0, 0.30, 0.20};
  sign.needs_face = true;
  sign.lateral_limit_m = 0.6;
  sign.range_m = 1.5;
  scene.landmarks.push_back(sign);
  TruthObserver observer(scene, quiet());
  const Counts counts = drive(observer, 0.0, 2.5, 0.0, 0.0);
  EXPECT_EQ(counts.observed, 1);
  EXPECT_EQ(counts.crossed, 1);
  EXPECT_NEAR(counts.crossed_at_x, 2.0, 0.021);
}

namespace
{

std::shared_ptr<const uamc_course::CourseSnapshot> real_course()
{
  const std::string data = UAMC_COURSE_DATA_DIR;
  return uamc_course::CourseSnapshot::build(
    uamc_course::load_graphml_file(data + "/Competition_track_graph.graphml"),
    uamc_course::load_overlay_file(data + "/practice_intermediate_section_overlay.yaml"));
}

YAML::Node manifest()
{
  return YAML::LoadFile(std::string(UAMC_SIM_CONFIG_DIR) + "/course_intermediate.json");
}

bool in_boxes(const YAML::Node & boxes, double x, double y)
{
  for (const auto & b : boxes) {
    if (b[0].as<double>() <= x && x <= b[2].as<double>() && b[1].as<double>() <= y &&
      y <= b[3].as<double>())
    {
      return true;
    }
  }
  return false;
}

}  // namespace

TEST(Route, TheIntermediateRouteIsConnectedAndT2BuildsItWithoutRefusals)
{
  const auto course = real_course();
  const YAML::Node m = manifest();
  const YAML::Node route = m["route"];
  std::vector<uamc_course::EdgeId> edges;
  const auto path = uamc_course::plan_route_reference(
    *course, m["start"].as<std::string>(), route["via"].as<std::vector<std::string>>(),
    route["to"].as<std::string>(), uamc_course::ReferenceConfig{}, &edges);
  ASSERT_TRUE(path);
  EXPECT_TRUE(uamc_course::route_is_legal(*course, edges));
  EXPECT_GT(path->length(), 20.0);
  EXPECT_LT(path->length(), 40.0);

  // It starts at the declared start pose (D12), goes through the junction and round the
  // roundabout, and ends on the bottom road before the bays.
  const auto * start = course->find_start(m["start"].as<std::string>());
  ASSERT_NE(start, nullptr);
  EXPECT_NEAR(path->points().front().x, start->x, 1e-6);
  EXPECT_NEAR(path->points().front().y, start->y, 1e-6);
  EXPECT_NEAR(path->points().front().yaw, start->yaw_rad, 0.05);
  std::set<std::string> nodes;
  for (const auto id : edges) {
    nodes.insert(course->find_edge(id)->from);
    nodes.insert(course->find_edge(id)->to);
  }
  for (const char * node : {"51", "56", "318", "341", "333", "55", "54", "245", "242", "227"}) {
    EXPECT_TRUE(nodes.count(node)) << "route misses node " << node;
  }
  EXPECT_EQ(course->find_edge(edges.back())->to, "227");

  // Nothing T2 refused (the movement list in the decisions page) is used by a route edge,
  // apart from the straight passes through 242 and 245, which build.
  const std::set<std::string> refused = {
    "186", "187", "199", "200", "206", "207", "208", "210", "262", "270", "402", "482"};
  for (const auto & n : nodes) {
    EXPECT_FALSE(refused.count(n)) << "route uses refused node " << n;
  }
}

TEST(Route, EveryMovementInsideTheSectionBuilds)
{
  const auto course = real_course();
  const YAML::Node boxes = manifest()["section"]["boxes"];
  std::vector<const uamc_course::Edge *> inside;
  for (const auto & edge : course->edges()) {
    const auto * a = course->find_node(edge.from);
    const auto * b = course->find_node(edge.to);
    if (in_boxes(boxes, a->x, a->y) && in_boxes(boxes, b->x, b->y)) {
      inside.push_back(&edge);
    }
  }
  ASSERT_GT(inside.size(), 100u);
  int movements = 0;
  for (const auto * first : inside) {
    for (const auto * second : inside) {
      if (first->to != second->from || second->to == first->from) {
        continue;  // not consecutive, or a U-turn
      }
      ++movements;
      const auto outcome = uamc_course::build_reference(*course, {first->id, second->id});
      EXPECT_TRUE(outcome.ok()) << "movement " << first->id << " -> " << second->id << " at node "
                                << first->to << " is refused";
    }
  }
  EXPECT_GT(movements, 100);
}

TEST(Route, LandmarksOnTheRouteGetAlongRoutePositionsInOrder)
{
  const auto course = real_course();
  const YAML::Node m = manifest();
  const auto path = uamc_course::plan_route_reference(
    *course, m["start"].as<std::string>(), m["route"]["via"].as<std::vector<std::string>>(),
    m["route"]["to"].as<std::string>(), uamc_course::ReferenceConfig{});

  // A world index with a pose for everything the overlay names; the poses are irrelevant to
  // the along-route values, which come from edge and offset.
  YAML::Node index;
  const auto & overlay = course->overlay();
  for (const auto & s : overlay.signs) {
    index["signs"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");
  }
  for (const auto & s : overlay.signals) {
    index["signals"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");
  }
  for (const auto & s : overlay.stop_lines) {
    index["stop_lines"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");
  }
  for (const auto & s : overlay.crosswalks) {
    index["crosswalks"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");
  }
  for (const auto & s : overlay.parking_bays) {
    index["parking_bays"][s.id] = YAML::Load("{x: 9.45, y: 0.54, yaw: 3.1416}");
  }
  ObserverConfig config;
  const TruthScene scene = build_scene(*course, index, default_camera(), path, config);

  std::map<std::string, const Landmark *> by_id;
  for (const auto & l : scene.landmarks) {
    by_id[l.id] = &l;
  }
  // On the route, in route order: stop line, ring yield line and sign, parking sign, bay.
  for (const char * id : {"sl_junction_south", "sign_roundabout_318", "sl_ring_318",
      "sign_parking_bays", "bay_s2", "bay_s1"})
  {
    ASSERT_TRUE(by_id.count(id)) << id;
    ASSERT_EQ(by_id[id]->route_s.size(), 1U) << id;
  }
  const auto s_of = [&](const char * id) {return by_id[id]->route_s[0];};
  EXPECT_LT(s_of("sl_junction_south"), s_of("sign_roundabout_318"));
  EXPECT_LT(s_of("sign_roundabout_318"), s_of("sl_ring_318"));
  EXPECT_LT(s_of("sl_ring_318"), s_of("sign_parking_bays"));
  EXPECT_LT(s_of("sign_parking_bays"), s_of("bay_s2"));
  EXPECT_LT(s_of("bay_s2"), s_of("bay_s1"));
  EXPECT_LT(s_of("bay_s1"), path->length());
  EXPECT_EQ(by_id["sl_junction_south"]->edge_id, "1069");
  // The roundabout entry from node 342 and its sign are off this route.
  EXPECT_TRUE(by_id["sl_ring_342"]->route_s.empty());
  EXPECT_TRUE(by_id["sign_roundabout_342"]->route_s.empty());
}

TEST(Route, ALoopRouteReportsEachLandmarkOnThePassTheCarIsOn)
{
  // A 4 m square loop of 1 m edges (16 nodes) driven twice, a stop line 0.5 m along edge 6 (on the
  // east side, away from the corners). The same crossing on the second lap is a different route
  // position, and the event says which.
  uamc_course::GraphData graph;
  const double corners[4][2] = {{0, 0}, {4, 0}, {4, 4}, {0, 4}};
  std::vector<uamc_course::EdgeId> lap;
  for (int side = 0; side < 4; ++side) {
    const double dx = (corners[(side + 1) % 4][0] - corners[side][0]) / 4.0;
    const double dy = (corners[(side + 1) % 4][1] - corners[side][1]) / 4.0;
    for (int step = 0; step < 4; ++step) {
      const int index = side * 4 + step;
      graph.nodes.push_back({"N" + std::to_string(index), corners[side][0] + dx * step,
          corners[side][1] + dy * step});
    }
  }
  for (int index = 0; index < 16; ++index) {
    uamc_course::Edge edge;
    edge.id = index + 1;
    edge.from = "N" + std::to_string(index);
    edge.to = "N" + std::to_string((index + 1) % 16);
    edge.length_m = 1.0;
    graph.edges.push_back(edge);
    lap.push_back(edge.id);
  }
  uamc_course::Overlay overlay;
  overlay.id = "loop";
  overlay.revision = "1";
  overlay.source = "unit test";
  overlay.stop_lines.push_back({"sl_loop", 6, 0.5, "stop"});
  const auto course = uamc_course::CourseSnapshot::build(graph, overlay);
  std::vector<uamc_course::EdgeId> twice = lap;
  twice.insert(twice.end(), lap.begin(), lap.end());
  const auto built = uamc_course::build_reference(*course, twice);
  ASSERT_TRUE(built.ok());
  const auto shared = std::make_shared<const uamc_course::ArcLengthPath>(*built.path);
  const auto index = YAML::Load(
    "{signs: {}, signals: {}, stop_lines: {sl_loop: {x: 0, y: 0, yaw: 0}}, crosswalks: {}, "
    "parking_bays: {}}");
  ObserverConfig config;
  config.along_sigma_m = 0.0;
  TruthObserver observer(build_scene(*course, index, default_camera(), shared, config), config);
  const auto passes = shared->s_of_edge_offset(6, 0.5);
  ASSERT_EQ(passes.size(), 2U);

  std::vector<double> crossings;
  for (double s = 0.0; s < shared->length() - 0.05; s += 0.02) {
    const auto at = shared->at(s);
    for (const auto & event : observer.observe({at.x, at.y, at.yaw}).landmarks) {
      if (event.crossed) {
        EXPECT_TRUE(event.along_route_valid);
        crossings.push_back(event.s_m);
      }
    }
  }
  ASSERT_EQ(crossings.size(), 2U);
  EXPECT_NEAR(crossings[0], passes[0], 1e-9);
  EXPECT_NEAR(crossings[1], passes[1], 1e-9);
  EXPECT_GT(passes[1] - passes[0], 10.0);
}


TEST(SignalFault, StaleStopsOnlyAfterDeliveringVisibleSignals)
{
  uamc_sim::SignalPublishGate gate("stale");
  EXPECT_TRUE(gate.publish(false));
  EXPECT_TRUE(gate.publish(true));
  EXPECT_TRUE(gate.publish(true));
  EXPECT_TRUE(gate.publish(true));
  EXPECT_FALSE(gate.publish(true));
  EXPECT_FALSE(gate.force_unknown());
  uamc_sim::SignalPublishGate unknown("unknown");
  EXPECT_TRUE(unknown.publish(true));
  EXPECT_TRUE(unknown.force_unknown());
}

TEST(Visibility, RecordedGreenHoldAndEntryKeepTheConfiguredHeadVisible)
{
  const auto config = YAML::LoadFile(std::string(UAMC_SIM_CONFIG_DIR) + "/course_intermediate.json");
  const double forward = config["signals"]["tl_junction"]["head_forward_m"].as<double>();
  // Course-index line and normal, and the pose recorded in the first green attempt.
  const double yaw = 1.5978167759821658;
  const double x = 15.292975538049541 - 0.30 * std::sin(yaw) + forward * std::cos(yaw);
  const double y = 2.939905092166942 + 0.30 * std::cos(yaw) + forward * std::sin(yaw);
  TruthScene scene;
  scene.camera = default_camera();
  scene.heads.push_back({"tl", {x, y, yaw}, {"north"}});
  TruthObserver observer(scene, quiet());
  EXPECT_EQ(observer.observe({15.35030, 2.23000, 1.44862}).signal_heads.size(), 1u);
  EXPECT_EQ(observer.observe({15.35030, 2.53837, 1.44862}).signal_heads.size(), 1u);
  EXPECT_EQ(observer.observe({15.35030, 2.64000, 1.44862}).signal_heads.size(), 1u);
}

TEST(Route, TheCrosswalkZonesAreSeenWholeWhereTheCarDecides)
{
  // B9 (S-10, Q-1): the widened zones stay whole in view where the car takes its release. The
  // hold pose is 0.67 m before the near edge; east road also needs views in its release window.
  const auto course = real_course();
  const YAML::Node m = manifest();
  const auto path = uamc_course::plan_route_reference(
    *course, m["start"].as<std::string>(), m["route"]["via"].as<std::vector<std::string>>(),
    m["route"]["to"].as<std::string>(), uamc_course::ReferenceConfig{});
  const auto & overlay = course->overlay();
  YAML::Node index;
  for (const auto & s : overlay.signs) {index["signs"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");}
  for (const auto & s : overlay.signals) {index["signals"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");}
  for (const auto & s : overlay.stop_lines) {index["stop_lines"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");}
  for (const auto & s : overlay.crosswalks) {index["crosswalks"][s.id] = YAML::Load("{x: 0, y: 0, yaw: 0}");}
  for (const auto & s : overlay.parking_bays) {index["parking_bays"][s.id] = YAML::Load("{x: 9.45, y: 0.54, yaw: 3.1416}");}
  auto config = quiet();
  config.area_range_m = 2.5;
  TruthObserver observer(build_scene(*course, index, default_camera(), path, config), config);
  const auto near_s = [&](const std::string & id) {
      const auto it = std::find_if(overlay.crosswalks.begin(), overlay.crosswalks.end(),
        [&](const auto & crosswalk) {return crosswalk.id == id;});
      return path->s_of_edge_offset(it->edge, it->offset_m).at(0);
    };
  const auto coverage_at = [&](const std::string & zone, double axle_s) {
      const auto p = path->at(axle_s);
      for (const auto & z : observer.observe({p.x, p.y, p.yaw}).zones) {
        if (z.zone_id == zone) {return z.coverage;}
      }
      return 0.0;
    };
  const double junction = near_s("cw_junction_south") - 0.67;
  for (const double ds : {-0.1, 0.0, 0.1}) {
    EXPECT_DOUBLE_EQ(coverage_at("z_cw_junction_south", junction + ds), 1.0) << ds;
  }
  const double east = near_s("cw_east_road") - 0.67;
  EXPECT_DOUBLE_EQ(coverage_at("z_cw_east_road", east), 1.0);
  // At 1.9 m back the widened east zone's coverage is 0.8 (whole before widening).
  for (const double back : {1.6, 1.7, 1.8}) {
    EXPECT_DOUBLE_EQ(coverage_at("z_cw_east_road", east - back), 1.0) << back;
  }
  const auto zone = std::find_if(overlay.zones.begin(), overlay.zones.end(),
    [](const auto & z) {return z.id == "z_cw_junction_south";});
  ASSERT_NE(zone, overlay.zones.end());
  bool inside = false;
  const auto & poly = zone->polygon;
  for (size_t i = 0, j = poly.size() - 1; i < poly.size(); j = i++) {
    if ((poly[i].y > 2.715) != (poly[j].y > 2.715) &&
      15.04 < (poly[j].x - poly[i].x) * (2.715 - poly[i].y) /
      (poly[j].y - poly[i].y) + poly[i].x) {inside = !inside;}
  }
  EXPECT_TRUE(inside);
}
