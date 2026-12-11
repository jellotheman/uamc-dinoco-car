#include <cmath>
#include <sstream>
#include <stdexcept>
#include <vector>

#include "gtest/gtest.h"
#include "opencv2/core.hpp"

#include "detection_core.hpp"
#include "yolox_detector.hpp"

namespace uamc::detection
{
namespace
{
constexpr int kClasses = 3;
constexpr int kCols = 5 + kClasses;

// 416 x 320 input: strides 8, 16, 32 give 52x40, 26x20 and 13x10 cells.
constexpr int kRows = 2080 + 520 + 130;

DecodeConfig config()
{
  DecodeConfig c;
  c.input = {416, 320};
  c.strides = {8, 16, 32};
  c.num_classes = kClasses;
  c.score_threshold = 0.3F;
  return c;
}

std::vector<float> empty_tensor()
{
  return std::vector<float>(static_cast<size_t>(kRows) * kCols, 0.0F);
}

// One anchor row: raw offsets (dx, dy), log sizes (lw, lh), objectness, class scores.
void set_row(std::vector<float> & t, int row, float dx, float dy, float lw, float lh, float obj,
  std::vector<float> classes)
{
  float * r = t.data() + static_cast<size_t>(row) * kCols;
  r[0] = dx; r[1] = dy; r[2] = lw; r[3] = lh; r[4] = obj;
  for (size_t i = 0; i < classes.size(); ++i) {r[5 + i] = classes[i];}
}

TEST(Letterbox, FitsTheSourceIntoTheInputKeepingTheAspectRatio)
{
  const Letterbox box = compute_letterbox({640, 480}, {416, 320});
  EXPECT_NEAR(box.scale, 0.65, 1e-9);
  EXPECT_EQ(box.resized_width, 416);
  EXPECT_EQ(box.resized_height, 312);
  EXPECT_EQ(box.input_width, 416);
  EXPECT_EQ(box.input_height, 320);
}

TEST(Letterbox, PadsTheBottomWithTheGreyAndKeepsTheImageTopLeft)
{
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(10, 20, 30));
  const Letterbox box = compute_letterbox({640, 480}, {416, 320});
  const cv::Mat out = apply_letterbox(image, box);
  ASSERT_EQ(out.cols, 416);
  ASSERT_EQ(out.rows, 320);
  ASSERT_EQ(out.type(), CV_8UC3);
  EXPECT_EQ(out.at<cv::Vec3b>(0, 0), cv::Vec3b(10, 20, 30));
  EXPECT_EQ(out.at<cv::Vec3b>(311, 415), cv::Vec3b(10, 20, 30));
  EXPECT_EQ(out.at<cv::Vec3b>(312, 0), cv::Vec3b(114, 114, 114));
  EXPECT_EQ(out.at<cv::Vec3b>(319, 415), cv::Vec3b(114, 114, 114));
}

TEST(Letterbox, NarrowSourcePadsTheRight)
{
  const Letterbox box = compute_letterbox({100, 200}, {320, 320});
  EXPECT_NEAR(box.scale, 1.6, 1e-9);
  EXPECT_EQ(box.resized_width, 160);
  EXPECT_EQ(box.resized_height, 320);
}

TEST(Letterbox, RejectsEmptySizes)
{
  EXPECT_THROW(compute_letterbox({0, 480}, {416, 320}), std::invalid_argument);
  EXPECT_THROW(compute_letterbox({640, 480}, {416, 0}), std::invalid_argument);
}

TEST(DecodeYolox, ReadsGridOffsetsStrideAndScore)
{
  auto t = empty_tensor();
  // Stride 16 starts at row 2080; cell (gx 5, gy 3) is row 2080 + 3 * 26 + 5.
  set_row(t, 2080 + 3 * 26 + 5, 0.25F, -0.5F, std::log(2.0F), std::log(1.5F), 0.9F,
    {0.1F, 0.2F, 0.8F});
  const auto found = decode_yolox({t.data(), kRows, kCols}, config());
  ASSERT_EQ(found.size(), 1U);
  const float cx = (5 + 0.25F) * 16;
  const float cy = (3 - 0.5F) * 16;
  EXPECT_NEAR(found[0].box.x1, cx - 16, 1e-3);
  EXPECT_NEAR(found[0].box.x2, cx + 16, 1e-3);
  EXPECT_NEAR(found[0].box.y1, cy - 12, 1e-3);
  EXPECT_NEAR(found[0].box.y2, cy + 12, 1e-3);
  EXPECT_EQ(found[0].class_id, 2);
  EXPECT_NEAR(found[0].score, 0.72F, 1e-5);
}

TEST(DecodeYolox, UsesEachStridesOwnGrid)
{
  auto t = empty_tensor();
  set_row(t, 52 * 2 + 1, 0, 0, 0, 0, 1.0F, {1.0F, 0, 0});            // stride 8, gx 1, gy 2
  set_row(t, 2080 + 520 + 9 * 13 + 12, 0, 0, 0, 0, 1.0F, {0, 1.0F, 0});  // stride 32, gx 12, gy 9
  auto found = decode_yolox({t.data(), kRows, kCols}, config());
  ASSERT_EQ(found.size(), 2U);
  EXPECT_EQ(found[0].class_id, 0);
  EXPECT_NEAR(found[0].box.x1, 1 * 8 - 4, 1e-3);   // width exp(0) * 8 centred on gx * 8
  EXPECT_NEAR(found[0].box.y1, 2 * 8 - 4, 1e-3);
  EXPECT_EQ(found[1].class_id, 1);
  EXPECT_NEAR(found[1].box.x1, 12 * 32 - 16, 1e-3);
  EXPECT_NEAR(found[1].box.y2, 9 * 32 + 16, 1e-3);
}

TEST(DecodeYolox, DropsScoresBelowTheThreshold)
{
  auto t = empty_tensor();
  set_row(t, 100, 0, 0, 0, 0, 0.5F, {0.5F, 0, 0});  // 0.25 < 0.3
  EXPECT_TRUE(decode_yolox({t.data(), kRows, kCols}, config()).empty());
}

TEST(DecodeYolox, RefusesAShapeThatDoesNotMatchTheInputSize)
{
  auto t = empty_tensor();
  EXPECT_THROW(decode_yolox({t.data(), kRows - 1, kCols}, config()), std::invalid_argument);
  EXPECT_THROW(decode_yolox({t.data(), kRows, kCols + 1}, config()), std::invalid_argument);
  DecodeConfig odd = config();
  odd.input = {420, 320};  // not a multiple of the largest stride
  EXPECT_THROW(decode_yolox({t.data(), kRows, kCols}, odd), std::invalid_argument);
}

TEST(Nms, KeepsTheBestOfOverlappingBoxesOfOneClass)
{
  std::vector<Detection> in = {
    {{0, 0, 10, 10}, 1, 0.6F}, {{1, 1, 11, 11}, 1, 0.9F}, {{50, 50, 60, 60}, 1, 0.5F}};
  const auto out = non_max_suppression(in, 0.45F);
  ASSERT_EQ(out.size(), 2U);
  EXPECT_NEAR(out[0].score, 0.9F, 1e-6);
  EXPECT_NEAR(out[1].score, 0.5F, 1e-6);
}

TEST(Nms, DoesNotSuppressAcrossClasses)
{
  std::vector<Detection> in = {{{0, 0, 10, 10}, 1, 0.6F}, {{0, 0, 10, 10}, 2, 0.9F}};
  EXPECT_EQ(non_max_suppression(in, 0.45F).size(), 2U);
}

TEST(Nms, LimitsTheCountKeepingTheBest)
{
  std::vector<Detection> in;
  for (int i = 0; i < 10; ++i) {
    in.push_back({{i * 20.0F, 0, i * 20.0F + 10, 10}, 0, 0.1F + 0.05F * i});
  }
  const auto out = non_max_suppression(in, 0.45F, 3);
  ASSERT_EQ(out.size(), 3U);
  EXPECT_NEAR(out[0].score, 0.55F, 1e-5);
}

TEST(ToSource, UndoesTheLetterboxAndClipsToTheImage)
{
  const Letterbox box = compute_letterbox({640, 480}, {416, 320});
  std::vector<Detection> in = {{{65, 65, 130, 130}, 0, 0.8F}, {{400, 300, 430, 330}, 1, 0.7F}};
  const auto out = to_source(in, box);
  ASSERT_EQ(out.size(), 2U);
  EXPECT_NEAR(out[0].box.x1, 100, 1e-3);
  EXPECT_NEAR(out[0].box.y2, 200, 1e-3);
  EXPECT_NEAR(out[1].box.x2, 640, 1e-3);  // clipped
  EXPECT_NEAR(out[1].box.y2, 480, 1e-3);
}

TEST(ToSource, DropsBoxesThatLieOnlyInThePadding)
{
  const Letterbox box = compute_letterbox({640, 480}, {416, 320});
  std::vector<Detection> in = {{{10, 314, 60, 319}, 0, 0.9F}};
  EXPECT_TRUE(to_source(in, box).empty());
}

TEST(ClassNames, ParsesOnePerLineIgnoringBlanksAndComments)
{
  std::istringstream in("# signs\nstop\n\n  parking  \r\n# note\ntraffic_light\n");
  const auto names = parse_class_names(in);
  ASSERT_EQ(names.size(), 3U);
  EXPECT_EQ(names[0], "stop");
  EXPECT_EQ(names[1], "parking");
  EXPECT_EQ(names[2], "traffic_light");
}

TEST(ClassNames, RejectsDuplicates)
{
  std::istringstream in("stop\nstop\n");
  EXPECT_THROW(parse_class_names(in), std::invalid_argument);
}

// The whole core behind the backend seam, with a canned network output.
class FixtureBackend : public InferenceBackend
{
public:
  explicit FixtureBackend(std::vector<float> t)
  : tensor_(std::move(t)) {}
  RawTensor infer(const cv::Mat & input) override
  {
    last_input_size = input.size();
    return {tensor_.data(), kRows, kCols};
  }
  cv::Size last_input_size;

private:
  std::vector<float> tensor_;
};

TEST(YoloxDetector, RunsPreprocessBackendAndPostprocessInSourcePixels)
{
  auto t = empty_tensor();
  // A box centred at input (208, 144) (stride 16 cell 13, 9 plus 0.0 offsets), 2 x 3 cells wide.
  set_row(t, 2080 + 9 * 26 + 13, 0.0F, 0.0F, std::log(4.0F), std::log(5.0F), 0.9F, {0.0F, 0.9F, 0.0F});
  auto backend = std::make_unique<FixtureBackend>(t);
  FixtureBackend * fixture = backend.get();
  YoloxOptions options;
  options.input = {416, 320};
  options.num_classes = kClasses;
  options.score_threshold = 0.3F;
  YoloxDetector detector(std::move(backend), options);
  cv::Mat image(480, 640, CV_8UC3, cv::Scalar(0, 0, 0));
  const auto found = detector.detect(image);
  EXPECT_EQ(fixture->last_input_size, cv::Size(416, 320));
  ASSERT_EQ(found.size(), 1U);
  EXPECT_EQ(found[0].class_id, 1);
  // Input box x 176..240, y 126..186 (centre 208 x 144, width 64, height 80) over scale 0.65.
  EXPECT_NEAR(found[0].box.x1, (208.0F - 32) / 0.65F, 1e-2);
  EXPECT_NEAR(found[0].box.x2, (208.0F + 32) / 0.65F, 1e-2);
  EXPECT_NEAR(found[0].box.y1, (144.0F - 40) / 0.65F, 1e-2);
}

TEST(YoloxDetector, RefusesAnEmptyImage)
{
  YoloxOptions options;
  YoloxDetector detector(std::make_unique<FixtureBackend>(empty_tensor()), options);
  EXPECT_THROW(detector.detect(cv::Mat()), std::invalid_argument);
}

}  // namespace
}  // namespace uamc::detection
