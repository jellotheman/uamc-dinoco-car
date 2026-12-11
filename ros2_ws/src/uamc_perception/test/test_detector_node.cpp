#include <chrono>
#include <cmath>
#include <functional>
#include <cstdio>
#include <fstream>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "detector_node.hpp"

namespace uamc::detection
{
namespace
{
using namespace std::chrono_literals;

constexpr int kClasses = 3;
constexpr int kRows = 2730;  // 416 x 320 at strides 8, 16, 32
constexpr int kCols = 5 + kClasses;

// A model that always sees one box (class 1, centre input (208, 144), 64 x 80) and takes `delay`.
class FakeBackend : public InferenceBackend
{
public:
  FakeBackend(std::chrono::milliseconds delay, int rows)
  : delay_(delay), rows_(rows), tensor_(static_cast<size_t>(rows) * kCols, 0.0F)
  {
    if (rows == kRows) {
      float * r = tensor_.data() + static_cast<size_t>(2080 + 9 * 26 + 13) * kCols;
      r[2] = std::log(4.0F); r[3] = std::log(5.0F); r[4] = 0.9F; r[6] = 0.9F;
    }
  }
  RawTensor infer(const cv::Mat &) override
  {
    std::this_thread::sleep_for(delay_);
    return {tensor_.data(), rows_, kCols};
  }

private:
  std::chrono::milliseconds delay_;
  int rows_;
  std::vector<float> tensor_;
};

class DetectorNodeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    class_file_ = std::string(::testing::TempDir()) + "classes_" +
      ::testing::UnitTest::GetInstance()->current_test_info()->name() + ".txt";
    std::ofstream(class_file_) << "# test\nstop\nparking\ntraffic_light\n";
    helper_ = std::make_shared<rclcpp::Node>("detector_test_helper");
    publisher_ = helper_->create_publisher<sensor_msgs::msg::Image>(
      "/camera/image_raw", rclcpp::SensorDataQoS());
    subscription_ = helper_->create_subscription<vision_msgs::msg::Detection2DArray>(
      "/perception/detections", 10,
      [this](vision_msgs::msg::Detection2DArray::ConstSharedPtr m) {received_.push_back(*m);});
  }
  void TearDown() override {std::remove(class_file_.c_str());}

  rclcpp::NodeOptions options(bool with_model = true) const
  {
    rclcpp::NodeOptions o;
    std::vector<rclcpp::Parameter> p = {rclcpp::Parameter("score_threshold", 0.3)};
    if (with_model) {
      p.emplace_back("model_param", "fake.param");
      p.emplace_back("model_bin", "fake.bin");
      p.emplace_back("class_names_file", class_file_);
    }
    o.parameter_overrides(p);
    return o;
  }

  static BackendFactory fake(std::chrono::milliseconds delay = 0ms, int rows = kRows)
  {
    return [delay, rows](const BackendConfig &, std::string &) -> std::unique_ptr<InferenceBackend> {
             return std::make_unique<FakeBackend>(delay, rows);
           };
  }

  sensor_msgs::msg::Image image(int sec, const std::string & frame = "camera_optical_frame") const
  {
    sensor_msgs::msg::Image m;
    m.header.stamp.sec = sec;
    m.header.frame_id = frame;
    m.width = 640;
    m.height = 480;
    m.encoding = "rgb8";
    m.step = 640 * 3;
    m.data.assign(static_cast<size_t>(640) * 480 * 3, 90);
    return m;
  }

  void spin_until(rclcpp::Node::SharedPtr node, const std::function<bool()> & done, std::chrono::milliseconds limit = 5000ms)
  {
    rclcpp::executors::SingleThreadedExecutor executor;
    executor.add_node(node);
    executor.add_node(helper_);
    const auto end = std::chrono::steady_clock::now() + limit;
    while (!done() && std::chrono::steady_clock::now() < end) {executor.spin_some(20ms);}
    executor.remove_node(helper_);
    executor.remove_node(node);
  }

  std::string class_file_;
  rclcpp::Node::SharedPtr helper_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr publisher_;
  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr subscription_;
  std::vector<vision_msgs::msg::Detection2DArray> received_;
};

TEST_F(DetectorNodeTest, WithoutAModelItIsIdleAndPublishesNothing)
{
  auto node = std::make_shared<DetectorNode>(options(false), fake());
  EXPECT_FALSE(node->active());
  publisher_->publish(image(10));
  spin_until(node, [] {return false;}, 1s);
  EXPECT_TRUE(received_.empty());
  EXPECT_EQ(node->stats().frames_received, 0U);
}

TEST_F(DetectorNodeTest, AModelThatFailsToLoadLeavesTheNodeIdle)
{
  auto failing = [](const BackendConfig &, std::string & error) -> std::unique_ptr<InferenceBackend> {
      error = "model file not readable";
      return nullptr;
    };
  auto node = std::make_shared<DetectorNode>(options(), failing);
  EXPECT_FALSE(node->active());
  auto throwing = [](const BackendConfig &, std::string &) -> std::unique_ptr<InferenceBackend> {
      throw std::runtime_error("boom");
    };
  EXPECT_FALSE(std::make_shared<DetectorNode>(options(), throwing)->active());
}

TEST_F(DetectorNodeTest, AnUnreadableClassListLeavesTheNodeIdle)
{
  rclcpp::NodeOptions o = options();
  o.parameter_overrides({{"model_param", "a"}, {"model_bin", "b"}, {"class_names_file", "/nonexistent/classes.txt"}});
  EXPECT_FALSE(std::make_shared<DetectorNode>(o, fake())->active());
}

TEST_F(DetectorNodeTest, PublishesTheImagesOwnHeaderAndNamedDetectionsInSourcePixels)
{
  auto node = std::make_shared<DetectorNode>(options(), fake());
  ASSERT_TRUE(node->active());
  spin_until(node, [] {return false;}, 1s);  // let discovery settle
  publisher_->publish(image(42, "cam"));
  spin_until(node, [this] {return !received_.empty();});
  ASSERT_FALSE(received_.empty());
  const auto & out = received_.front();
  EXPECT_EQ(out.header.stamp.sec, 42);
  EXPECT_EQ(out.header.frame_id, "cam");
  ASSERT_EQ(out.detections.size(), 1U);
  const auto & d = out.detections[0];
  EXPECT_EQ(d.header.stamp.sec, 42);
  ASSERT_EQ(d.results.size(), 1U);
  EXPECT_EQ(d.results[0].hypothesis.class_id, "parking");
  EXPECT_NEAR(d.results[0].hypothesis.score, 0.81, 1e-4);
  EXPECT_NEAR(d.bbox.center.position.x, 208.0 / 0.65, 1e-2);
  EXPECT_NEAR(d.bbox.center.position.y, 144.0 / 0.65, 1e-2);
  EXPECT_NEAR(d.bbox.size_x, 64.0 / 0.65, 1e-2);
  EXPECT_NEAR(d.bbox.size_y, 80.0 / 0.65, 1e-2);
}

TEST_F(DetectorNodeTest, KeepsOnlyTheLatestFrameWhileBusyAndNeverPublishesAStaleOne)
{
  // 150 ms per frame at 100 Hz pacing: of 8 frames sent at once only some are taken, the last always.
  rclcpp::NodeOptions o = options();
  o.parameter_overrides({{"model_param", "a"}, {"model_bin", "b"}, {"class_names_file", class_file_},
      {"rate_hz", 100.0}, {"score_threshold", 0.3}});
  auto node = std::make_shared<DetectorNode>(o, fake(150ms));
  spin_until(node, [] {return false;}, 1s);
  for (int i = 1; i <= 8; ++i) {
    publisher_->publish(image(i));
    spin_until(node, [] {return false;}, 20ms);
  }
  spin_until(node, [this] {return !received_.empty() && received_.back().header.stamp.sec == 8;}, 5s);
  ASSERT_FALSE(received_.empty());
  EXPECT_EQ(received_.back().header.stamp.sec, 8);
  EXPECT_LT(received_.size(), 8U);
  int last = 0;
  for (const auto & m : received_) {
    EXPECT_GT(m.header.stamp.sec, last);  // in order, no repeats
    last = m.header.stamp.sec;
  }
  EXPECT_GT(node->stats().frames_dropped, 0U);
}

TEST_F(DetectorNodeTest, PacesPublishingToTheConfiguredRate)
{
  rclcpp::NodeOptions o = options();
  o.parameter_overrides({{"model_param", "a"}, {"model_bin", "b"}, {"class_names_file", class_file_},
      {"rate_hz", 5.0}, {"score_threshold", 0.3}});
  auto node = std::make_shared<DetectorNode>(o, fake());
  spin_until(node, [] {return false;}, 1s);
  const auto start = std::chrono::steady_clock::now();
  int sent = 0;
  while (std::chrono::steady_clock::now() - start < 2s) {
    publisher_->publish(image(++sent));
    spin_until(node, [] {return false;}, 20ms);
  }
  // About 5 per second for 2 s (the first at once): well under the 100 frames sent.
  EXPECT_GE(received_.size(), 6U);
  EXPECT_LE(received_.size(), 13U);
}

TEST_F(DetectorNodeTest, IgnoresAZeroStamp)
{
  auto node = std::make_shared<DetectorNode>(options(), fake());
  spin_until(node, [] {return false;}, 1s);
  publisher_->publish(image(0));
  spin_until(node, [&node] {return node->stats().frames_rejected > 0;});
  EXPECT_EQ(node->stats().frames_rejected, 1U);
  EXPECT_TRUE(received_.empty());
}

TEST_F(DetectorNodeTest, AModelOfTheWrongShapeFailsTheFrameNotTheNode)
{
  auto node = std::make_shared<DetectorNode>(options(), fake(0ms, 100));
  spin_until(node, [] {return false;}, 1s);
  publisher_->publish(image(5));
  spin_until(node, [&node] {return node->stats().failures > 0;});
  EXPECT_EQ(node->stats().failures, 1U);
  EXPECT_TRUE(received_.empty());
  EXPECT_TRUE(node->active());
}

}  // namespace
}  // namespace uamc::detection
