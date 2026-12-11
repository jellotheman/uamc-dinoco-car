// Offline evaluation over the shared cores (T8c): matching, bands, range and light state.
#include <algorithm>
#include <cmath>
#include <tuple>
#include <sstream>

#include "gtest/gtest.h"
#include "opencv2/imgproc.hpp"

#include "evaluation_core.hpp"
#include "observation_fixture.hpp"

namespace uamc::evaluation
{
namespace
{

using observation::draw_housing;
using observation::kHeight;
using observation::kWidth;
using observation::sim_camera;

PixelRect rect_of(const observation::PixelBox & b)
{
  return {b.cx - b.width / 2, b.cy - b.height / 2, b.cx + b.width / 2, b.cy + b.height / 2};
}

const char * kHeader =
  "frame\tsplit\tsession\tclass\tobject_id\tx1\ty1\tx2\ty2\trange_m\tbearing_rad\tlamp_state\tview_distance_m\n";

FrameTruth sign_frame(const observation::CameraGeometry & camera, double ahead, double left = -0.25)
{
  FrameTruth truth;
  truth.frame = "f0";
  truth.split = "holdout";
  truth.session = "s9";
  truth.view_distance_m = ahead;
  TruthObject sign;
  sign.class_name = "stop";
  sign.object_id = "sign_a";
  sign.box = rect_of(observation::sign_box(camera, ahead, left, 0.20, 0.06));
  sign.range_m = std::hypot(ahead, left);
  truth.objects.push_back(sign);
  return truth;
}

cv::Mat grey()
{
  return cv::Mat(kHeight, kWidth, CV_8UC3, cv::Scalar(120, 120, 120));
}

TEST(ObjectsTsv, FramesAreGroupedAndABackgroundRowIsAFrameWithNoObject)
{
  std::istringstream in(std::string(kHeader) +
    "a\ttrain\ts0\tstop\tsign_x\t10.0\t20.0\t30.0\t40.0\t1.5000\t0.1000\t\t1.200\n"
    "a\ttrain\ts0\ttraffic_light\ttl\t50.0\t60.0\t70.0\t90.0\t1.2000\t-0.1000\tgreen\t1.200\n"
    "b\tholdout\ts2\t-\t\t\t\t\t\t\t\t\t\n");
  const auto frames = parse_objects_tsv(in);
  ASSERT_EQ(frames.size(), 2u);
  EXPECT_EQ(frames[0].objects.size(), 2u);
  EXPECT_EQ(frames[0].objects[1].lamp_state, "green");
  EXPECT_DOUBLE_EQ(frames[0].objects[0].box.x2, 30.0);
  EXPECT_DOUBLE_EQ(frames[0].view_distance_m, 1.2);
  EXPECT_TRUE(frames[1].objects.empty());
  EXPECT_LT(frames[1].view_distance_m, 0.0);
  EXPECT_EQ(frames[1].split, "holdout");
}

TEST(ObjectsTsv, AnotherColumnLayoutIsRefused)
{
  std::istringstream in("frame\tsplit\nx\ty\n");
  EXPECT_THROW(parse_objects_tsv(in), std::invalid_argument);
  std::istringstream empty("");
  EXPECT_THROW(parse_objects_tsv(empty), std::invalid_argument);
}

TEST(Bands, ARangeBelongsToTheNearestOfTheFourWithinAQuarterMetre)
{
  Options options;
  EXPECT_DOUBLE_EQ(band_of(0.55, options), 0.5);
  EXPECT_DOUBLE_EQ(band_of(1.18, options), 1.0);
  EXPECT_DOUBLE_EQ(band_of(1.30, options), 1.5);
  EXPECT_DOUBLE_EQ(band_of(2.24, options), 2.0);
  EXPECT_LT(band_of(2.30, options), 0.0);
  EXPECT_LT(band_of(0.20, options), 0.0);
}

TEST(Iou, KnownOverlaps)
{
  EXPECT_DOUBLE_EQ(iou({0, 0, 10, 10}, {0, 0, 10, 10}), 1.0);
  EXPECT_NEAR(iou({0, 0, 10, 10}, {5, 0, 15, 10}), 1.0 / 3.0, 1e-12);  // 50 / (100 + 100 - 50)
  EXPECT_DOUBLE_EQ(iou({0, 0, 10, 10}, {20, 20, 30, 30}), 0.0);
}

TEST(EvaluateFrame, AFoundSignGetsItsRangeFromTheKnownSizeCore)
{
  const auto camera = sim_camera();
  const auto truth = sign_frame(camera, 1.0);
  const auto result = evaluate_frame(truth, oracle_detections(truth), grey(), camera, Options{});
  ASSERT_EQ(result.objects.size(), 1u);
  const auto & r = result.objects[0];
  EXPECT_TRUE(r.found);
  EXPECT_NEAR(r.iou, 1.0, 1e-9);
  EXPECT_DOUBLE_EQ(r.band_m, 1.0);
  ASSERT_TRUE(r.range_valid);
  EXPECT_NEAR(r.range_error_m, 0.0, 0.03);   // box from the same pinhole: only the model's own slack
  EXPECT_TRUE(result.false_positives.empty());
}

TEST(EvaluateFrame, ALitHousingIsReadByTheLightStateCore)
{
  const auto camera = sim_camera();
  for (const auto & [lit, colour, name] : {std::tuple{0, cv::Scalar(0, 0, 255), "red"},
      std::tuple{1, cv::Scalar(0, 255, 255), "yellow"}, std::tuple{2, cv::Scalar(0, 255, 0), "green"}})
  {
    cv::Mat image = grey();
    const auto box = draw_housing(image, camera, 1.0, 0.25, lit, colour);
    FrameTruth truth;
    truth.frame = "f";
    truth.view_distance_m = 1.0;
    TruthObject head;
    head.class_name = "traffic_light";
    head.box = rect_of(box);
    head.range_m = std::hypot(1.0, 0.25);
    head.lamp_state = name;
    truth.objects.push_back(head);
    const auto result = evaluate_frame(truth, oracle_detections(truth), image, camera, Options{});
    ASSERT_EQ(result.objects.size(), 1u);
    EXPECT_EQ(result.objects[0].lamp_true, name);
    EXPECT_EQ(result.objects[0].lamp_read, name);
    EXPECT_TRUE(result.objects[0].range_valid);
  }
}

TEST(EvaluateFrame, ASignWithNoDetectionIsMissedAndHasNoRange)
{
  const auto camera = sim_camera();
  const auto result = evaluate_frame(sign_frame(camera, 1.0), {}, grey(), camera, Options{});
  ASSERT_EQ(result.objects.size(), 1u);
  EXPECT_FALSE(result.objects[0].found);
  EXPECT_FALSE(result.objects[0].range_valid);
  EXPECT_TRUE(result.false_positives.empty());
}

TEST(EvaluateFrame, ABoxThatOverlapsTooLittleIsNotAFindAndBecomesAFalsePositive)
{
  const auto camera = sim_camera();
  auto truth = sign_frame(camera, 1.0);
  auto d = oracle_detections(truth);
  d[0].box.y2 += (d[0].box.y2 - d[0].box.y1) * 2.0;   // the sign and its pole: a third of the overlap
  const auto result = evaluate_frame(truth, d, grey(), camera, Options{});
  EXPECT_FALSE(result.objects[0].found);
  ASSERT_EQ(result.false_positives.size(), 1u);
  EXPECT_DOUBLE_EQ(result.false_positives[0].band_m, 1.0);
  EXPECT_EQ(result.false_positives[0].class_name, "stop");
}

TEST(EvaluateFrame, TheWrongClassOnTheRightPlaceIsAConfusionNotAFind)
{
  const auto camera = sim_camera();
  const auto truth = sign_frame(camera, 1.0);
  auto d = oracle_detections(truth);
  d[0].class_name = "roundabout";
  const auto result = evaluate_frame(truth, d, grey(), camera, Options{});
  EXPECT_FALSE(result.objects[0].found);
  EXPECT_EQ(result.objects[0].confused_with, "roundabout");
  ASSERT_EQ(result.false_positives.size(), 1u);
}

TEST(EvaluateFrame, OneDetectionServesOnlyOneObject)
{
  const auto camera = sim_camera();
  auto truth = sign_frame(camera, 1.0);
  truth.objects.push_back(truth.objects[0]);   // two identical objects, one detection
  auto d = oracle_detections(truth);
  d.resize(1);
  const auto result = evaluate_frame(truth, d, grey(), camera, Options{});
  EXPECT_EQ(int(result.objects[0].found) + int(result.objects[1].found), 1);
}

TEST(EvaluateFrame, ADetectionInABackgroundFrameIsAFalsePositiveWithoutABandWhenNoDistanceIsKnown)
{
  FrameTruth truth;
  truth.frame = "bg";
  const auto result = evaluate_frame(truth, {{"stop", 0.8, {10, 10, 30, 30}}}, grey(), std::nullopt, Options{});
  ASSERT_EQ(result.false_positives.size(), 1u);
  EXPECT_LT(result.false_positives[0].band_m, 0.0);
}

TEST(Results, EveryRowHasTheHeadersColumns)
{
  const auto camera = sim_camera();
  const auto truth = sign_frame(camera, 1.5);
  auto d = oracle_detections(truth);
  d.push_back({"stop", 0.3, {0, 0, 9, 9}});
  std::ostringstream out;
  write_results_header(out);
  write_results(out, evaluate_frame(truth, d, grey(), camera, Options{}));
  std::istringstream in(out.str());
  std::string line;
  size_t rows = 0;
  while (std::getline(in, line)) {
    EXPECT_EQ(std::count(line.begin(), line.end(), '\t'), static_cast<long>(kResultColumns.size() - 1)) << line;
    ++rows;
  }
  EXPECT_EQ(rows, 3u);   // header, the object, the false positive
}

}  // namespace
}  // namespace uamc::evaluation
