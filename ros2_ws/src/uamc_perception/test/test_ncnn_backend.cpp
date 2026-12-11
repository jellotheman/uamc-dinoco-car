#include <cstdio>
#include <fstream>
#include <string>

#include "gtest/gtest.h"
#include "opencv2/core.hpp"

#include "ncnn_backend.hpp"

namespace uamc::detection
{
namespace
{
// A network with no weights: the input reshaped into 49920 rows of 8 values in channel-major order,
// so the output shows exactly which pixel values reached the model and in which channel order.
class NcnnBackendTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    base_ = std::string(::testing::TempDir()) + "uamc_ncnn_backend_test";
    std::ofstream(base_ + ".param")
      << "7767517\n2 2\nInput in0 0 1 in0 0=416 1=320 2=3\n"
         "Reshape out0 1 1 in0 out0 0=8 1=49920 2=-233\n";
    std::ofstream(base_ + ".bin").close();
  }
  void TearDown() override
  {
    std::remove((base_ + ".param").c_str());
    std::remove((base_ + ".bin").c_str());
  }
  NcnnConfig config() const
  {
    NcnnConfig c;
    c.param_path = base_ + ".param";
    c.bin_path = base_ + ".bin";
    return c;
  }
  static cv::Mat bgr() {return cv::Mat(320, 416, CV_8UC3, cv::Scalar(10, 20, 30));}
  std::string base_;
};

TEST_F(NcnnBackendTest, ReturnsTheModelsOutputAsRowsAndColumns)
{
  std::string error;
  auto backend = NcnnBackend::load(config(), error);
  ASSERT_TRUE(backend) << error;
  const RawTensor out = backend->infer(bgr());
  EXPECT_EQ(out.rows, 49920);
  EXPECT_EQ(out.cols, 8);
  EXPECT_FLOAT_EQ(out.data[0], 10.0F);                    // first channel is blue
  EXPECT_FLOAT_EQ(out.data[2 * 416 * 320], 30.0F);        // third is red
}

TEST_F(NcnnBackendTest, SwapsToRgbWhenTheModelWantsIt)
{
  NcnnConfig c = config();
  c.rgb_input = true;
  std::string error;
  auto backend = NcnnBackend::load(c, error);
  ASSERT_TRUE(backend) << error;
  const RawTensor out = backend->infer(bgr());
  EXPECT_FLOAT_EQ(out.data[0], 30.0F);
  EXPECT_FLOAT_EQ(out.data[2 * 416 * 320], 10.0F);
}

TEST_F(NcnnBackendTest, AppliesMeanThenNorm)
{
  NcnnConfig c = config();
  c.mean = {5.F, 5.F, 5.F};
  c.norm = {2.F, 2.F, 2.F};
  std::string error;
  auto backend = NcnnBackend::load(c, error);
  ASSERT_TRUE(backend) << error;
  const RawTensor out = backend->infer(bgr());
  EXPECT_FLOAT_EQ(out.data[0], 10.0F);
  EXPECT_FLOAT_EQ(out.data[2 * 416 * 320], 50.0F);
}

TEST_F(NcnnBackendTest, WorksWithTwoThreads)
{
  NcnnConfig c = config();
  c.num_threads = 2;
  std::string error;
  auto backend = NcnnBackend::load(c, error);
  ASSERT_TRUE(backend) << error;
  EXPECT_EQ(backend->infer(bgr()).rows, 49920);
}

TEST_F(NcnnBackendTest, ExplainsAMissingFile)
{
  NcnnConfig c = config();
  c.bin_path = "/nonexistent/model.bin";
  std::string error;
  EXPECT_FALSE(NcnnBackend::load(c, error));
  EXPECT_NE(error.find("/nonexistent/model.bin"), std::string::npos);
}

TEST_F(NcnnBackendTest, RefusesAParamFileThatIsNotNcnn)
{
  std::ofstream(base_ + ".param") << "not a model\n";
  std::string error;
  EXPECT_FALSE(NcnnBackend::load(config(), error));
  EXPECT_FALSE(error.empty());
}

TEST_F(NcnnBackendTest, ThrowsForAnUnknownBlobName)
{
  NcnnConfig c = config();
  c.output_name = "nope";
  std::string error;
  auto backend = NcnnBackend::load(c, error);
  ASSERT_TRUE(backend) << error;
  EXPECT_THROW(backend->infer(bgr()), std::runtime_error);
}

TEST_F(NcnnBackendTest, ProvidesTheYoloFocusLayerThatConvertedModelsUse)
{
  std::ofstream(base_ + ".param")
    << "7767517\n3 3\nInput in0 0 1 in0 0=4 1=4 2=3\n"
       "YoloV5Focus focus 1 1 in0 f\nReshape out0 1 1 f out0 0=4 1=12 2=-233\n";
  cv::Mat image(4, 4, CV_8UC3);
  for (int y = 0; y < 4; ++y) {
    for (int x = 0; x < 4; ++x) {image.at<cv::Vec3b>(y, x) = cv::Vec3b(4 * y + x, 4 * y + x, 4 * y + x);}
  }
  std::string error;
  auto backend = NcnnBackend::load(config(), error);
  ASSERT_TRUE(backend) << error;
  const RawTensor out = backend->infer(image);
  ASSERT_EQ(out.rows, 12);
  ASSERT_EQ(out.cols, 4);
  // Row p is output channel p; its four values are the 2 x 2 output, row-major. Phases are
  // (row 0, col 0), (row 1, col 0), (row 0, col 1), (row 1, col 1), three channels each.
  const float expected[4][4] = {{0, 2, 8, 10}, {4, 6, 12, 14}, {1, 3, 9, 11}, {5, 7, 13, 15}};
  for (int phase = 0; phase < 4; ++phase) {
    for (int k = 0; k < 4; ++k) {
      EXPECT_FLOAT_EQ(out.data[(phase * 3) * 4 + k], expected[phase][k]) << phase << "," << k;
    }
  }
}

}  // namespace
}  // namespace uamc::detection
