// The observation step over one frame at a time: voting, then range and light state (T8b, D5).
#include <cmath>

#include "gtest/gtest.h"
#include "opencv2/imgproc.hpp"

#include "observation_fixture.hpp"
#include "observation_pipeline.hpp"

namespace uamc::observation
{
namespace
{

const cv::Scalar kRed(0, 0, 255);
const cv::Scalar kGreen(0, 255, 0);

FrameInput frame_with_light(const CameraGeometry & camera, double ahead, int lit, const cv::Scalar & colour,
  double score = 0.8)
{
  FrameInput frame;
  frame.image = cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  const auto box = draw_housing(frame.image, camera, ahead, 0.25, lit, colour);
  frame.detections.push_back({"traffic_light", score, box});
  frame.camera = camera;
  return frame;
}

FrameInput frame_with_sign(const CameraGeometry & camera, double ahead, const std::string & name,
  double score = 0.7)
{
  FrameInput frame;
  frame.image = cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
  frame.detections.push_back({name, score, sign_box(camera, ahead, -0.25, 0.20, 0.06)});
  frame.camera = camera;
  return frame;
}

// S5 (stage B review): the offline evaluation and the node read the same names.
TEST(PipelineConfigFrom, ReadsTheNamesOfObservationYamlAndKeepsDefaultsForTheRest)
{
  MapParameters values({{"light_min_peak", "130"}, {"sign_height_m", "0.07"}, {"sign_window", "7"},
      {"sign_required", "4"}, {"car_class", "car"}, {"lidar_min_points", "5"}});
  const auto config = pipeline_config_from(values);
  EXPECT_EQ(config.light.min_peak, 130);
  EXPECT_NEAR(config.sign_height_m, 0.07, 1e-12);
  EXPECT_EQ(config.sign_rule.window, 7);
  EXPECT_EQ(config.sign_rule.required, 4);
  EXPECT_EQ(config.car_class, "car");
  EXPECT_EQ(config.lidar.min_points, 5u);
  const PipelineConfig defaults;
  EXPECT_EQ(config.light.min_contrast, defaults.light.min_contrast);
  EXPECT_EQ(config.signal_rule.window, defaults.signal_rule.window);
  EXPECT_NEAR(config.light_height_m, defaults.light_height_m, 1e-12);
}

TEST(ObservationPipeline, ASignIsConfirmedOnTheThirdFrameOfFiveAndPlacedByKnownSize)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  EXPECT_TRUE(pipeline.process(frame_with_sign(camera, 1.0, "stop")).signs.empty());
  EXPECT_TRUE(pipeline.process(frame_with_sign(camera, 1.0, "stop")).signs.empty());
  const auto result = pipeline.process(frame_with_sign(camera, 1.0, "stop"));
  ASSERT_EQ(result.signs.size(), 1u);
  const auto & sign = result.signs[0];
  EXPECT_EQ(sign.sign_class, "stop");
  EXPECT_EQ(sign.votes, 3);
  EXPECT_EQ(sign.window, 5);
  EXPECT_NEAR(sign.confidence, 0.7, 1e-9);
  ASSERT_TRUE(sign.placement.valid);
  EXPECT_NEAR(sign.placement.ahead_m, 1.0, 0.05);
  EXPECT_NEAR(sign.placement.left_m, -0.25, 0.04);
}

TEST(ObservationPipeline, ASingleSpuriousDetectionIsNeverPublished)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  EXPECT_TRUE(pipeline.process(frame_with_sign(camera, 1.0, "priority", 0.95)).signs.empty());
  for (int i = 0; i < 6; ++i) {
    EXPECT_TRUE(pipeline.process(FrameInput{{}, cv::Mat(), camera, std::nullopt}).signs.empty());
  }
}

TEST(ObservationPipeline, TwoSignClassesAreVotedApart)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  FrameResult result;
  for (int i = 0; i < 3; ++i) {
    auto frame = frame_with_sign(camera, 1.0, "stop");
    frame.detections.push_back({"parking", 0.6, sign_box(camera, 1.2, 0.25, 0.20, 0.06)});
    result = pipeline.process(frame);
  }
  ASSERT_EQ(result.signs.size(), 2u);
}

TEST(ObservationPipeline, ASignWithNoCameraGeometryIsStillConfirmedButHasNoRange)
{
  ObservationPipeline pipeline;
  FrameResult result;
  for (int i = 0; i < 3; ++i) {
    FrameInput frame;
    frame.detections.push_back({"stop", 0.8, {320, 200, 20, 20}});
    result = pipeline.process(frame);
  }
  ASSERT_EQ(result.signs.size(), 1u);
  EXPECT_FALSE(result.signs[0].placement.valid);
  EXPECT_FALSE(result.signs[0].placement.reason.empty());
}

TEST(ObservationPipeline, ALightIsReadFromTheCropAndConfirmedByVote)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  FrameResult result;
  for (int i = 0; i < 2; ++i) {
    result = pipeline.process(frame_with_light(camera, 1.2, 0, kRed));
    ASSERT_EQ(result.signals.size(), 1u);
    EXPECT_EQ(result.signals[0].state, LightColour::Unknown) << "two votes of three needed";
  }
  result = pipeline.process(frame_with_light(camera, 1.2, 0, kRed));
  ASSERT_EQ(result.signals.size(), 1u);
  EXPECT_EQ(result.signals[0].state, LightColour::Red);
  EXPECT_EQ(result.signals[0].votes, 3);
  ASSERT_TRUE(result.signals[0].placement.valid);
  EXPECT_NEAR(result.signals[0].placement.ahead_m, 1.2, 0.08);
  EXPECT_NEAR(result.signals[0].placement.left_m, 0.25, 0.04);
}

TEST(ObservationPipeline, ALightBoxCutByTheImageEdgeIsNeitherPlacedNorRead)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  FrameResult result;
  for (int i = 0; i < 4; ++i) {
    auto frame = frame_with_light(camera, 1.2, 0, kRed);
    // Pushed down so the housing runs off the bottom of the frame, as the detector clips it.
    auto & box = frame.detections[0].box;
    box.cy = kHeight - box.height / 2.0;
    result = pipeline.process(frame);
  }
  ASSERT_EQ(result.signals.size(), 1u);
  EXPECT_EQ(result.signals[0].state, LightColour::Unknown);
  EXPECT_FALSE(result.signals[0].placement.valid);
  EXPECT_NE(result.signals[0].reason.find("edge"), std::string::npos) << result.signals[0].reason;
}

TEST(ObservationPipeline, ALightThatChangesNeedsThreeFramesOfTheNewState)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  for (int i = 0; i < 5; ++i) {pipeline.process(frame_with_light(camera, 1.2, 0, kRed));}
  auto result = pipeline.process(frame_with_light(camera, 1.2, 2, kGreen));
  EXPECT_EQ(result.signals[0].state, LightColour::Red) << "one green frame does not flip it";
  pipeline.process(frame_with_light(camera, 1.2, 2, kGreen));
  result = pipeline.process(frame_with_light(camera, 1.2, 2, kGreen));
  EXPECT_EQ(result.signals[0].state, LightColour::Green);
}

TEST(ObservationPipeline, AHousingWithNoLampLitIsUnknownNotAGuess)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  FrameResult result;
  for (int i = 0; i < 4; ++i) {result = pipeline.process(frame_with_light(camera, 1.2, -1, kRed));}
  ASSERT_EQ(result.signals.size(), 1u);
  EXPECT_EQ(result.signals[0].state, LightColour::Unknown);
  EXPECT_FALSE(result.signals[0].reason.empty());
}

TEST(ObservationPipeline, NoHousingMeansNoSignalReport)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  for (int i = 0; i < 3; ++i) {pipeline.process(frame_with_light(camera, 1.2, 0, kRed));}
  EXPECT_TRUE(pipeline.process(FrameInput{{}, cv::Mat(), camera, std::nullopt}).signals.empty());
}

TEST(ObservationPipeline, ALightWithoutAnImageIsUnknown)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  FrameInput frame;
  frame.detections.push_back({"traffic_light", 0.9, {320, 240, 10, 40}});
  frame.camera = camera;
  const auto result = pipeline.process(frame);
  ASSERT_EQ(result.signals.size(), 1u);
  EXPECT_EQ(result.signals[0].state, LightColour::Unknown);
}

std::vector<BodyPoint> wall(double x, double y_from, double y_to)
{
  std::vector<BodyPoint> points;
  for (double y = y_from; y <= y_to + 1e-9; y += 0.02) {points.push_back({x, y});}
  return points;
}

FrameInput frame_with_pedestrian(const CameraGeometry & camera, bool with_scan, const char * name = "pedestrian")
{
  FrameInput frame;
  // A 0.12 m wide, 0.3 m tall doll 1.0 m ahead of the camera.
  const auto left = project(camera, 1.23, 0.06, 0.15);
  const auto right = project(camera, 1.23, -0.06, 0.15);
  frame.detections.push_back({name, 0.6, {0.5 * (left.first + right.first), left.second,
      std::abs(left.first - right.first), 100}});
  frame.camera = camera;
  if (with_scan) {
    frame.scan = wall(1.23, -0.05, 0.05);
    const auto behind = wall(3.0, -1.0, 1.0);
    frame.scan->insert(frame.scan->end(), behind.begin(), behind.end());
  }
  return frame;
}

TEST(ObservationPipeline, APedestrianNeedsTwoOfThreeAndGetsItsRangeFromTheLidar)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  EXPECT_TRUE(pipeline.process(frame_with_pedestrian(camera, true)).objects.empty());
  const auto result = pipeline.process(frame_with_pedestrian(camera, true));
  ASSERT_EQ(result.objects.size(), 1u);
  EXPECT_EQ(result.objects[0].kind, ObjectKind::Pedestrian);
  EXPECT_EQ(result.objects[0].votes, 2);
  EXPECT_EQ(result.objects[0].window, 3);
  EXPECT_TRUE(result.objects[0].placement.valid);
  EXPECT_NEAR(result.objects[0].placement.ahead_m, 1.23, 0.03);
}

TEST(ObservationPipeline, AnObstacleCarUsesTheSameLidarSeam)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  pipeline.process(frame_with_pedestrian(camera, true, "obstacle_car"));
  const auto result = pipeline.process(frame_with_pedestrian(camera, true, "obstacle_car"));
  ASSERT_EQ(result.objects.size(), 1u);
  EXPECT_EQ(result.objects[0].kind, ObjectKind::ObstacleCar);
}

TEST(ObservationPipeline, AnObjectWithNoLidarRangeIsReportedUnplacedNotInvented)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  pipeline.process(frame_with_pedestrian(camera, false));
  const auto result = pipeline.process(frame_with_pedestrian(camera, false));
  EXPECT_TRUE(result.objects.empty());
  ASSERT_EQ(result.unplaced.size(), 1u);
  EXPECT_NE(result.unplaced[0].find("pedestrian"), std::string::npos);
}

TEST(ObservationPipeline, ConfiguredClassNamesDecideWhatALightPedestrianAndCarAre)
{
  PipelineConfig config;
  config.light_class = "traffic light";
  config.pedestrian_class = "person";
  config.car_class = "car";
  const auto camera = sim_camera();
  ObservationPipeline pipeline(config);
  pipeline.process(frame_with_pedestrian(camera, true, "person"));
  const auto result = pipeline.process(frame_with_pedestrian(camera, true, "person"));
  ASSERT_EQ(result.objects.size(), 1u);
  EXPECT_TRUE(result.signs.empty()) << "a person is not a sign";
}

TEST(ObservationPipeline, ResetForgetsTheVotes)
{
  const auto camera = sim_camera();
  ObservationPipeline pipeline;
  pipeline.process(frame_with_sign(camera, 1.0, "stop"));
  pipeline.process(frame_with_sign(camera, 1.0, "stop"));
  pipeline.reset();
  EXPECT_TRUE(pipeline.process(frame_with_sign(camera, 1.0, "stop")).signs.empty());
}

}  // namespace
}  // namespace uamc::observation
