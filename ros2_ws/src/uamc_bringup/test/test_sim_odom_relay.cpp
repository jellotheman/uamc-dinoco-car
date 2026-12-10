// The relay node turns /sim/odometry into odom -> base_link and /odometry/filtered, and reads
// nothing from /sim/truth.
#include <gtest/gtest.h>

#include <chrono>
#include <cmath>
#include <functional>
#include <limits>
#include <memory>
#include <vector>

#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"

#include "sim_odom_relay_node.hpp"

using namespace std::chrono_literals;

namespace
{

class SimOdomRelayTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}

  void SetUp() override
  {
    relay_ = std::make_shared<uamc::bringup::SimOdomRelay>(options());
    probe_ = std::make_shared<rclcpp::Node>("sim_odom_relay_probe");
    pub_ = probe_->create_publisher<nav_msgs::msg::Odometry>("/sim/odometry", 10);
    odom_sub_ = probe_->create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", 10, [this](nav_msgs::msg::Odometry::SharedPtr m) {odoms_.push_back(*m);});
    tf_sub_ = probe_->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 10, [this](tf2_msgs::msg::TFMessage::SharedPtr m) {
        for (const auto & t : m->transforms) {transforms_.push_back(t);}
      });
    executor_.add_node(relay_);
    executor_.add_node(probe_);
  }

  virtual rclcpp::NodeOptions options() {return rclcpp::NodeOptions();}

  nav_msgs::msg::Odometry sample(double x, double y, double yaw, double speed)
  {
    nav_msgs::msg::Odometry message;
    message.header.stamp = rclcpp::Time(10, 0);
    message.header.frame_id = "simulation_motion_reference";
    message.child_frame_id = "base_link";
    message.pose.pose.position.x = x;
    message.pose.pose.position.y = y;
    message.pose.pose.position.z = 0.07;
    message.pose.pose.orientation.z = std::sin(yaw / 2);
    message.pose.pose.orientation.w = std::cos(yaw / 2);
    message.twist.twist.linear.x = speed;
    message.twist.twist.angular.z = 0.1;
    return message;
  }

  bool wait_for(size_t count)
  {
    const auto end = std::chrono::steady_clock::now() + 5s;
    while (std::chrono::steady_clock::now() < end) {
      executor_.spin_some(20ms);
      if (odoms_.size() >= count && transforms_.size() >= count && ready_()) {return true;}
      pub_->publish(pending_);
    }
    return false;
  }

  std::shared_ptr<uamc::bringup::SimOdomRelay> relay_;
  std::shared_ptr<rclcpp::Node> probe_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  nav_msgs::msg::Odometry pending_;
  std::function<bool()> ready_{[] {return true;}};
  std::vector<nav_msgs::msg::Odometry> odoms_;
  std::vector<geometry_msgs::msg::TransformStamped> transforms_;
};

TEST_F(SimOdomRelayTest, PublishesOdomFramesTwistAndTfFromTheFirstSample)
{
  pending_ = sample(4.0, 1.0, 0.5, 0.2);
  ASSERT_TRUE(wait_for(1));
  const auto & first = odoms_.front();
  EXPECT_EQ(first.header.frame_id, "odom");
  EXPECT_EQ(first.child_frame_id, "base_link");
  EXPECT_NEAR(first.pose.pose.position.x, 0.0, 1e-9);
  EXPECT_NEAR(first.pose.pose.position.y, 0.0, 1e-9);
  EXPECT_NEAR(first.pose.pose.position.z, 0.0, 1e-9);
  EXPECT_NEAR(first.pose.pose.orientation.w, 1.0, 1e-9);
  EXPECT_NEAR(first.twist.twist.linear.x, 0.2, 1e-9);
  EXPECT_NEAR(first.twist.twist.angular.z, 0.1, 1e-9);
  EXPECT_EQ(first.header.stamp.sec, 10);

  const auto & tf = transforms_.front();
  EXPECT_EQ(tf.header.frame_id, "odom");
  EXPECT_EQ(tf.child_frame_id, "base_link");
  EXPECT_NEAR(tf.transform.translation.x, 0.0, 1e-9);
  EXPECT_EQ(tf.header.stamp.sec, 10);

  // A later sample is relative to the first one.
  odoms_.clear();
  transforms_.clear();
  pending_ = sample(4.0, 2.0, 0.5, 0.2);
  ready_ = [this] {return std::abs(odoms_.back().pose.pose.position.y) > 0.1;};
  ASSERT_TRUE(wait_for(1));
  const auto & later = odoms_.back();
  EXPECT_NEAR(later.pose.pose.position.x, std::sin(0.5), 1e-6);
  EXPECT_NEAR(later.pose.pose.position.y, std::cos(0.5), 1e-6);
  EXPECT_NEAR(transforms_.back().transform.translation.x, std::sin(0.5), 1e-6);
}

TEST_F(SimOdomRelayTest, DropsASampleWithANonFiniteTwistOrPose)
{
  pending_ = sample(0.0, 0.0, 0.0, std::numeric_limits<double>::quiet_NaN());
  auto end = std::chrono::steady_clock::now() + 500ms;
  while (std::chrono::steady_clock::now() < end) {
    pub_->publish(pending_);
    executor_.spin_some(20ms);
  }
  EXPECT_TRUE(odoms_.empty());
  EXPECT_TRUE(transforms_.empty());

  pending_ = sample(std::numeric_limits<double>::infinity(), 0.0, 0.0, 0.0);
  end = std::chrono::steady_clock::now() + 500ms;
  while (std::chrono::steady_clock::now() < end) {
    pub_->publish(pending_);
    executor_.spin_some(20ms);
  }
  EXPECT_TRUE(odoms_.empty());

  // A finite sample afterwards still relays, and the bad ones did not set the origin.
  pending_ = sample(4.0, 1.0, 0.5, 0.2);
  ASSERT_TRUE(wait_for(1));
  EXPECT_NEAR(odoms_.front().pose.pose.position.x, 0.0, 1e-9);
}

TEST_F(SimOdomRelayTest, NeverSubscribesToTruth)
{
  pending_ = sample(0.0, 0.0, 0.0, 0.0);
  ASSERT_TRUE(wait_for(1));
  EXPECT_TRUE(probe_->get_subscriptions_info_by_topic("/sim/truth").empty());
  EXPECT_EQ(probe_->get_subscriptions_info_by_topic("/sim/odometry").size(), 1u);
}

class ErroredRelayTest : public SimOdomRelayTest
{
protected:
  rclcpp::NodeOptions options() override
  {
    return rclcpp::NodeOptions().parameter_overrides({
      {"speed_scale", 0.87}, {"yaw_rate_bias_rps", 0.002}});
  }

  // Publishes a straight 0.2 m/s run of `seconds` at 10 Hz of sim stamps, then waits for it.
  void drive(double seconds)
  {
    const int count = static_cast<int>(seconds * 10.0) + 1;
    for (int i = 0; i < count; ++i) {
      auto message = sample(100.0 + 0.02 * i, 50.0, 0.3, 0.2);
      message.twist.twist.angular.z = 0.0;
      message.header.stamp = rclcpp::Time(10 + i / 10, (i % 10) * 100000000);
      pub_->publish(message);
      const auto end = std::chrono::steady_clock::now() + 2s;
      while (odoms_.size() < static_cast<size_t>(i + 1) && std::chrono::steady_clock::now() < end) {
        executor_.spin_some(10ms);
      }
    }
  }
};

TEST_F(ErroredRelayTest, DeadReckonsThePerturbedTwistAndPublishesTfConsistently)
{
  drive(10.0);
  ASSERT_EQ(odoms_.size(), 101u);
  const auto & last = odoms_.back();
  // 87 % of 0.2 m/s for 10 s, along a heading that the 0.002 rad/s bias has turned by 0.02 rad.
  EXPECT_NEAR(last.pose.pose.position.x, 0.87 * 0.2 * 10.0, 0.01);
  EXPECT_NEAR(last.pose.pose.position.y, 0.87 * 0.2 * 0.002 * 100.0 / 2.0, 1e-3);
  EXPECT_NEAR(2.0 * std::atan2(last.pose.pose.orientation.z, last.pose.pose.orientation.w), 0.02, 1e-6);
  EXPECT_NEAR(last.twist.twist.linear.x, 0.174, 1e-9);
  EXPECT_NEAR(last.twist.twist.angular.z, 0.002, 1e-9);
  EXPECT_EQ(last.header.frame_id, "odom");
  ASSERT_FALSE(transforms_.empty());
  EXPECT_NEAR(transforms_.back().transform.translation.x, last.pose.pose.position.x, 1e-12);
  EXPECT_NEAR(transforms_.back().transform.translation.y, last.pose.pose.position.y, 1e-12);
  EXPECT_NEAR(transforms_.back().transform.rotation.z, last.pose.pose.orientation.z, 1e-12);
  EXPECT_EQ(transforms_.back().header.stamp, last.header.stamp);
  EXPECT_TRUE(probe_->get_subscriptions_info_by_topic("/sim/truth").empty());
}

TEST_F(SimOdomRelayTest, AnInvalidErrorParameterStopsTheNode)
{
  EXPECT_THROW(
    uamc::bringup::SimOdomRelay(rclcpp::NodeOptions().parameter_overrides({{"speed_scale", 0.0}})),
    std::invalid_argument);
}

}  // namespace
