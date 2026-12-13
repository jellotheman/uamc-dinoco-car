// Tests of the Nav2 controller host with the installed RPP plugin, a real
// in-process costmap and a synthetic odom -> base_link transform. CMake pins
// the ROS domain (89) and localhost-only discovery.
#include <atomic>
#include <chrono>
#include <cmath>
#include <functional>
#include <fstream>
#include <limits>
#include <memory>
#include <mutex>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_tracking/testing/tracker_contract.hpp"
#include "uamc_tracking/tracker.hpp"
#include "uamc_tracking_nav2/nav2_controller_tracker.hpp"

namespace uamc
{
namespace
{
using namespace std::chrono_literals;
constexpr const char * HOST = "uamc_tracking_nav2/Nav2ControllerTracker";
constexpr double WHEELBASE = 0.232;

// Publishes odom -> base_link at 50 Hz with the current time, until paused.
class OdomTf
{
public:
  OdomTf()
  : node_(std::make_shared<rclcpp::Node>("host_test_tf")), broadcaster_(node_),
    thread_([this]() {run();}) {}
  ~OdomTf()
  {
    done_ = true;
    thread_.join();
  }
  void set_pose(double x, double y, double yaw)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    x_ = x;
    y_ = y;
    yaw_ = yaw;
  }
  void pause(bool paused) {paused_ = paused;}
  std::int64_t now_ns() {return node_->now().nanoseconds();}

private:
  void run()
  {
    while (!done_) {
      if (!paused_) {
        geometry_msgs::msg::TransformStamped transform;
        {
          std::lock_guard<std::mutex> lock(mutex_);
          transform.transform.translation.x = x_;
          transform.transform.translation.y = y_;
          transform.transform.rotation.z = std::sin(yaw_ / 2.0);
          transform.transform.rotation.w = std::cos(yaw_ / 2.0);
        }
        transform.header.stamp = node_->now();
        transform.header.frame_id = "odom";
        transform.child_frame_id = "base_link";
        broadcaster_.sendTransform(transform);
      }
      std::this_thread::sleep_for(20ms);
    }
  }

  rclcpp::Node::SharedPtr node_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::mutex mutex_;
  double x_{0.0}, y_{0.0}, yaw_{0.0};
  std::atomic<bool> paused_{false};
  std::atomic<bool> done_{false};
  std::thread thread_;
};

OdomTf & odom_tf()
{
  static OdomTf tf;
  return tf;
}

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
const auto * const environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

std::string read_file(const std::string & path)
{
  std::ifstream in(path);
  std::stringstream text;
  text << in.rdbuf();
  return text.str();
}

std::string replace_all(std::string text, const std::string & from, const std::string & to)
{
  for (size_t at = text.find(from); at != std::string::npos; at = text.find(from, at + to.size())) {
    text.replace(at, from.size(), to);
  }
  return text;
}

// The fixture is for a host named `tracker` with the controller `FollowPath`.
// Another instance name or controller name is a change to the file only.
std::string params_file(
  const std::string & name = "tracker", const std::string & controller_name = "FollowPath",
  const std::string & controller_class = "", const std::string & mirror_topic = "")
{
  auto text = read_file(UAMC_TEST_PARAMS);
  text = replace_all(text, "/tracker/tracker", "/tracker/" + name);
  if (controller_name != "FollowPath") {
    text = replace_all(text, "FollowPath", controller_name);
  }
  if (!controller_class.empty()) {
    text = replace_all(
      text, "nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
      controller_class);
  }
  if (!mirror_topic.empty()) {
    text = replace_all(text, "    min_tracking_speed: 0.05\n",
      "    min_tracking_speed: 0.05\n    costmap_mirror_topic: " + mirror_topic + "\n");
    text = replace_all(text, "use_collision_detection: false", "use_collision_detection: true");
    text = replace_all(text, "resolution: 0.1", "resolution: 0.05");
  }
  const auto path = "/tmp/uamc_host_test_" + name + "_" + controller_name + "_" +
    std::to_string(std::hash<std::string>{}(text)) + ".yaml";
  std::ofstream(path) << text;
  return path;
}

std::shared_ptr<Tracker> make_host(TrackerConfig config, const std::string & file)
{
  config.parameters_file = file;
  odom_tf();
  auto tracker = load_tracker(HOST, config);
  const auto host = std::dynamic_pointer_cast<Nav2ControllerTracker>(tracker);
  const auto end = std::chrono::steady_clock::now() + 30s;
  while (host && !host->ready() && std::chrono::steady_clock::now() < end) {
    std::this_thread::sleep_for(20ms);
  }
  if (!host || !host->ready()) {
    throw std::runtime_error("host did not become ready");
  }
  return tracker;
}

TrackerConfig named(const std::string & name)
{
  auto config = contract::contract_config();
  config.name = name;
  return config;
}

// A circle of `radius` through the origin, tangent to x, left (+) or right (-).
ReferencePath arc(double radius, double from_rad, double to_rad, double dx = 0.0, double dy = 0.0,
  double yaw = 0.0)
{
  const double side = radius > 0.0 ? 1.0 : -1.0;
  const double r = std::abs(radius);
  std::vector<ReferencePose> poses;
  for (double theta = from_rad; theta <= to_rad; theta += 0.01) {
    const double bx = r * std::sin(theta);
    const double by = side * r * (1.0 - std::cos(theta));
    poses.push_back({dx + bx * std::cos(yaw) - by * std::sin(yaw),
        dy + bx * std::sin(yaw) + by * std::cos(yaw), yaw + side * theta});
  }
  return contract::contract_path(std::move(poses));
}

// A free 6 m grid at 5 cm in odom from (-3, -3), the shape of /local_costmap/costmap, with the
// cells whose centres lie in [x0, x1] x [y0, y1] set to `value`.
nav_msgs::msg::OccupancyGrid grid_with(double x0, double x1, double y0, double y1, std::int8_t value)
{
  nav_msgs::msg::OccupancyGrid grid;
  grid.header.frame_id = "odom";
  grid.info.resolution = 0.05;
  grid.info.width = 120;
  grid.info.height = 120;
  grid.info.origin.position.x = -3.0;
  grid.info.origin.position.y = -3.0;
  grid.info.origin.orientation.w = 1.0;
  grid.data.assign(120 * 120, 0);
  for (std::uint32_t row = 0; row < 120; ++row) {
    for (std::uint32_t col = 0; col < 120; ++col) {
      const double x = -3.0 + (col + 0.5) * 0.05;
      const double y = -3.0 + (row + 0.5) * 0.05;
      if (x >= x0 && x <= x1 && y >= y0 && y <= y1) {
        grid.data[row * 120 + col] = value;
      }
    }
  }
  return grid;
}

// Contract: the same suite as pure pursuit, odom == base_link.
using contract::TrackerContract;
INSTANTIATE_TEST_SUITE_P(Trackers, TrackerContract,
  ::testing::Values(contract::TrackerCase{"Nav2Host", [](const TrackerConfig & config) {
      odom_tf().set_pose(0.0, 0.0, 0.0);
      return make_host(named("tracker"), params_file());
    }}));

TEST(Nav2Host, WantsTheOdomFrame)
{
  EXPECT_EQ(make_host(named("tracker"), params_file())->reference_frame(), ReferenceFrame::Odom);
}

TEST(Nav2Host, AnArcOfOneMetreGivesAtanOfTheWheelbaseOverTheRadius)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  const auto left = host->track(arc(1.0, 0.2, 1.3), 0.16, contract::contract_state());
  const auto right = host->track(arc(-1.0, 0.2, 1.3), 0.16, contract::contract_state());
  ASSERT_TRUE(left.steering && right.steering);
  EXPECT_NEAR(left.steering->steering_rad, std::atan(WHEELBASE), 1e-3);
  EXPECT_NEAR(left.steering->curvature, std::tan(std::atan(WHEELBASE)) / WHEELBASE, 1e-3);
  EXPECT_FALSE(left.steering->saturated);
  EXPECT_NEAR(right.steering->steering_rad, -std::atan(WHEELBASE), 1e-3);
}

TEST(Nav2Host, TheSameArcInAMovedOdomFrameGivesTheSameSteering)
{
  const double x = 1.5, y = -2.0, yaw = 0.7;
  odom_tf().set_pose(x, y, yaw);
  std::this_thread::sleep_for(200ms);
  auto host = make_host(named("tracker"), params_file());
  TrackerState state = contract::contract_state();
  state.x = x;
  state.y = y;
  state.yaw = yaw;
  const auto result = host->track(arc(1.0, 0.2, 1.3, x, y, yaw), 0.16, state);
  odom_tf().set_pose(0.0, 0.0, 0.0);
  ASSERT_TRUE(result.steering);
  EXPECT_NEAR(result.steering->steering_rad, std::atan(WHEELBASE), 2e-3);
}

TEST(Nav2Host, ASetpointOfZeroGivesTheSameCurvatureAsCruise)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  const auto path = arc(1.0, 0.2, 1.3);
  const auto cruise = host->track(path, 0.16, contract::contract_state());
  const auto zero = host->track(path, 0.0, contract::contract_state());
  const auto negative = host->track(path, -1.0, contract::contract_state());
  const auto not_a_number = host->track(
    path, std::numeric_limits<double>::quiet_NaN(), contract::contract_state());
  ASSERT_TRUE(cruise.steering && zero.steering && negative.steering && not_a_number.steering);
  EXPECT_NEAR(zero.steering->curvature, cruise.steering->curvature, 1e-9);
  EXPECT_NEAR(negative.steering->curvature, cruise.steering->curvature, 1e-9);
  EXPECT_NEAR(not_a_number.steering->curvature, cruise.steering->curvature, 1e-9);
}

TEST(Nav2Host, APathBehindTheCarIsNotARotationInPlace)
{
  // With rotate-to-heading on, RPP answers with zero speed and a spin, which
  // has no curvature and so cannot become steering.
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  std::vector<ReferencePose> poses;
  for (double x = -0.35; x >= -1.0001; x -= 0.05) {
    poses.push_back({x, 0.1, 3.14159});
  }
  const auto result = host->track(contract::contract_path(poses), 0.16, contract::contract_state());
  EXPECT_TRUE(result.steering) << (result.failure ? result.failure->reason : "");
}

TEST(Nav2Host, ReachingTheEndOfThePathDoesNotEndTracking)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  const auto at_the_end = contract::contract_path({{0.01, 0.0, 0.0}, {0.02, 0.0, 0.0}});
  for (int i = 0; i < 5; ++i) {
    EXPECT_TRUE(host->track(at_the_end, 0.16, contract::contract_state()).steering);
  }
  geometry_msgs::msg::Pose pose, goal;
  geometry_msgs::msg::Twist twist;
  EXPECT_FALSE(EndlessGoalChecker().isGoalReached(pose, goal, twist));
}

TEST(Nav2Host, DistrustedOdometryIsPoseUnavailableNotSteering)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  auto state = contract::contract_state();
  state.odometry_trusted = false;
  const auto result = host->track(arc(1.0, 0.2, 1.3), 0.16, state);
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::PoseUnavailable);
}

TEST(Nav2Host, StaleOdometryIsPoseUnavailableNotSteering)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  odom_tf().pause(true);
  std::this_thread::sleep_for(100ms);
  const auto last_ns = odom_tf().now_ns();
  auto state = contract::contract_state();
  auto path = arc(1.0, 0.2, 1.3);
  state.stamp_ns = last_ns + 1'000'000'000;
  path.stamp_ns = state.stamp_ns;
  const auto stale = host->track(path, 0.16, state);
  odom_tf().pause(false);
  EXPECT_FALSE(stale.steering);
  ASSERT_TRUE(stale.failure);
  EXPECT_EQ(stale.failure->failure, TrackFailure::PoseUnavailable);
  EXPECT_NE(stale.failure->reason.find("stale"), std::string::npos);
}

// The limit on the transform's age is the session's sensor timeout, passed as the reference age
// like the lookahead, not a copy in the parameters file.
TEST(Nav2Host, TheOdometryTimeoutIsTheSessionsSensorTimeout)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto config = named("tracker");
  config.max_reference_age_s = 2.0;
  auto host = make_host(config, params_file());
  odom_tf().pause(true);
  std::this_thread::sleep_for(100ms);
  const auto last_ns = odom_tf().now_ns();
  auto state = contract::contract_state();
  auto path = arc(1.0, 0.2, 1.3);
  state.stamp_ns = last_ns + 1'000'000'000;  // older than the file's 0.35 s, within 2 s
  path.stamp_ns = state.stamp_ns;
  const auto result = host->track(path, 0.16, state);
  odom_tf().pause(false);
  EXPECT_TRUE(result.steering) << (result.failure ? result.failure->reason : "");
}

TEST(Nav2Host, NonFiniteInputIsCannotTrackNotStraightAhead)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const auto result = host->track(
    contract::contract_path({{nan, nan, 0.0}, {nan, nan, 0.0}}), 0.16, contract::contract_state());
  EXPECT_FALSE(result.steering);
  ASSERT_TRUE(result.failure);
  EXPECT_EQ(result.failure->failure, TrackFailure::NoReference);
  // Non-finite state is not steered on either.
  auto state = contract::contract_state();
  state.x = nan;
  EXPECT_FALSE(host->track(arc(1.0, 0.2, 1.3), 0.16, state).steering);
}

TEST(Nav2Host, LoadsTheSameControllerUnderASecondInstanceName)
{
  // A second instance, or another nav2_core::Controller, is a file change:
  // another host name, controller name and class. The lookahead still comes
  // from the session.
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto config = named("second");
  config.lookahead_m = 0.35;
  auto host = make_host(config, params_file("second", "SecondInstance"));
  const auto node = std::dynamic_pointer_cast<Nav2ControllerTracker>(host)->node();
  EXPECT_EQ(node->get_name(), std::string("second"));
  EXPECT_DOUBLE_EQ(node->get_parameter("SecondInstance.lookahead_dist").as_double(), 0.35);
  EXPECT_FALSE(node->has_parameter("FollowPath.lookahead_dist"));
  EXPECT_TRUE(host->track(arc(1.0, 0.2, 1.3), 0.16, contract::contract_state()).steering);
}

TEST(Nav2Host, TheLookaheadComesFromTheSession)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto host = make_host(named("tracker"), params_file());
  const auto node = std::dynamic_pointer_cast<Nav2ControllerTracker>(host)->node();
  EXPECT_DOUBLE_EQ(node->get_parameter("FollowPath.lookahead_dist").as_double(), 0.60);
}

// B7, GC: with a costmap to mirror, RPP's own collision check sees what the local costmap holds.
TEST(Nav2Host, WithACostmapMirrorALethalBlockAheadIsACollisionAndAFreeGridSteers)
{
  odom_tf().set_pose(0.0, 0.0, 0.0);
  auto node = std::make_shared<rclcpp::Node>("host_test_grid");
  const auto publisher = node->create_publisher<nav_msgs::msg::OccupancyGrid>(
    "/host_test/costmap", rclcpp::QoS(1).reliable().transient_local());
  auto host = make_host(named("mirror"), params_file("mirror", "FollowPath", "", "/host_test/costmap"));
  const auto ahead = contract::contract_line(0.0, 0.0);
  // The mirror copies a grid on the costmap's next update (10 Hz): track until the wanted answer.
  const auto track_with = [&](nav_msgs::msg::OccupancyGrid grid, bool collision_wanted) {
      grid.header.stamp = node->now();
      publisher->publish(grid);
      TrackResult result;
      const auto end = std::chrono::steady_clock::now() + 5s;
      do {
        std::this_thread::sleep_for(100ms);
        result = host->track(ahead, 0.16, contract::contract_state());
        const bool collision = result.failure &&
          result.failure->reason.find("collision") != std::string::npos;
        if (collision == collision_wanted) {
          break;
        }
      } while (std::chrono::steady_clock::now() < end);
      return result;
    };
  const auto blocked = track_with(grid_with(0.20, 0.60, -0.30, 0.30, 100), true);
  ASSERT_TRUE(blocked.failure);
  EXPECT_EQ(blocked.failure->failure, TrackFailure::ControllerError);
  EXPECT_NE(blocked.failure->reason.find("collision"), std::string::npos);
  const auto free = track_with(grid_with(1.0, 0.0, 0.0, 0.0, 100), false);
  EXPECT_TRUE(free.steering);
}

TEST(Nav2Host, AnUnknownControllerClassNamesItAndTheKnownOnes)
{
  auto config = named("tracker");
  config.parameters_file = params_file("tracker", "FollowPath", "no_such_package::NoSuchController");
  try {
    load_tracker(HOST, config);
    FAIL() << "expected an exception";
  } catch (const std::runtime_error & error) {
    const std::string message = error.what();
    EXPECT_NE(message.find("no_such_package::NoSuchController"), std::string::npos);
    EXPECT_NE(message.find("RegulatedPurePursuitController"), std::string::npos);
  }
}

TEST(Nav2Host, NeedsAParametersFileAndAClass)
{
  EXPECT_THROW(load_tracker(HOST, named("tracker")), std::invalid_argument);
}

TEST(Nav2Host, TearsDownAndStartsAgain)
{
  for (int i = 0; i < 3; ++i) {
    auto host = make_host(named("tracker"), params_file());
    EXPECT_TRUE(host->track(arc(1.0, 0.2, 1.3), 0.16, contract::contract_state()).steering);
  }
}

TEST(Nav2Host, NotReadyUntilTheTransformExists)
{
  // A host built without odom -> base_link does not hold the caller up; it
  // answers "pose unavailable" until the transform arrives.
  odom_tf().pause(true);
  auto config = named("tracker");
  config.parameters_file = params_file();
  const auto started = std::chrono::steady_clock::now();
  auto tracker = load_tracker(HOST, config);
  EXPECT_LT(std::chrono::steady_clock::now() - started, 2s);
  const auto result = tracker->track(arc(1.0, 0.2, 1.3), 0.16, contract::contract_state());
  EXPECT_FALSE(result.steering);
  odom_tf().pause(false);
}

TEST(SteeringFromTwist, ConvertsCurvatureWithTheWheelbaseAndClamps)
{
  const auto arc = steering_from_twist(0.16, 0.16, WHEELBASE, 0.5);
  ASSERT_TRUE(arc.steering);
  EXPECT_DOUBLE_EQ(arc.steering->steering_rad, std::atan(WHEELBASE));
  EXPECT_FALSE(arc.steering->saturated);
  const auto left = steering_from_twist(0.16, 0.16 * 4.0, WHEELBASE, 0.5);
  const auto right = steering_from_twist(0.16, -0.16 * 4.0, WHEELBASE, 0.5);
  EXPECT_DOUBLE_EQ(left.steering->steering_rad, 0.5);
  EXPECT_TRUE(left.steering->saturated);
  EXPECT_DOUBLE_EQ(right.steering->steering_rad, -0.5);
  EXPECT_TRUE(right.steering->saturated);
  const auto straight = steering_from_twist(0.16, 0.0, WHEELBASE, 0.5);
  EXPECT_EQ(straight.steering->steering_rad, 0.0);
}

TEST(SteeringFromTwist, RefusesWhatItCannotConvert)
{
  const double nan = std::numeric_limits<double>::quiet_NaN();
  const double inf = std::numeric_limits<double>::infinity();
  for (const auto & result : {
      steering_from_twist(0.0, 0.0, WHEELBASE, 0.5), steering_from_twist(-0.1, 0.1, WHEELBASE, 0.5),
      steering_from_twist(nan, 0.1, WHEELBASE, 0.5), steering_from_twist(0.1, nan, WHEELBASE, 0.5),
      steering_from_twist(0.1, inf, WHEELBASE, 0.5)})
  {
    EXPECT_FALSE(result.steering);
    ASSERT_TRUE(result.failure);
    EXPECT_EQ(result.failure->failure, TrackFailure::ControllerError);
  }
}
}  // namespace
}  // namespace uamc
