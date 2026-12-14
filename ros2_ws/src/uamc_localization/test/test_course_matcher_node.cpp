// The course matcher node on the real graph and the team practice overlay: odometry and landmark
// events in, RouteProgress and the map -> odom transform out.
#include <chrono>
#include <cmath>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_localization/route_localizer.hpp"
#include "course_matcher_node.hpp"

namespace
{
using namespace std::chrono_literals;
using uamc_interfaces::msg::AuthorityStatusV2;
using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::RouteProgress;

const std::string kData = UAMC_COURSE_DATA_DIR;

class Rig
{
public:
  explicit Rig(const std::string & declared_start, bool arm_now = true, bool start_on_arm = true,
    const std::string & task = "")
  {
    rclcpp::NodeOptions options;
    options.parameter_overrides({
        {"graph_file", kData + "/Competition_track_graph.graphml"},
        {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
        {"start_id", declared_start},
        {"route_start_id", "start_route"},
        {"route_via", std::vector<std::string>{"318", "333"}},
        {"route_to", "227"},
        {"route_min_radius_m", 0.411},
        {"start_on_arm", start_on_arm},
      });
    if (!task.empty()) {
      auto overrides = options.parameter_overrides();
      overrides.emplace_back("task", task);
      options.parameter_overrides(overrides);
    }
    matcher = std::make_shared<uamc_localization::CourseMatcher>(options);
    peer = std::make_shared<rclcpp::Node>("matcher_test_peer");
    authority = peer->create_publisher<AuthorityStatusV2>("/authority/status", 10);
    odometry = peer->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", rclcpp::SensorDataQoS());
    landmarks = peer->create_publisher<LandmarkEvent>("/perception/landmarks", 20);
    lane = peer->create_publisher<uamc_interfaces::msg::LaneObservation>("/perception/lane", 5);
    progress_sub = peer->create_subscription<RouteProgress>(
      "/localization/route_progress", 10, [this](RouteProgress::ConstSharedPtr m) {progress.push_back(*m);});
    tf_sub = peer->create_subscription<tf2_msgs::msg::TFMessage>(
      "/tf", 10, [this](tf2_msgs::msg::TFMessage::ConstSharedPtr m) {
        for (const auto & t : m->transforms) {transforms.push_back(t);}
      });
    executor.add_node(matcher);
    executor.add_node(peer);
    const auto course = uamc_course::CourseSnapshot::build(
      uamc_course::load_graphml_file(kData + "/Competition_track_graph.graphml"),
      uamc_course::load_overlay_file(kData + "/practice_intermediate_section_overlay.yaml"));
    path = uamc_course::plan_route_reference(*course, "start_route", {"318", "333"}, "227", uamc_course::ReferenceConfig{});
    localizer_index = std::make_unique<uamc_localization::LandmarkIndex>(*course, *path);
    if (arm_now) {
      arm("arm-1");
    }
  }

  // The authority's status while armed under this arm identity (it is repeated; each call is one).
  void arm(const std::string & arm_id)
  {
    AuthorityStatusV2 status;
    status.armed = true;
    status.identity.arm_id = arm_id;
    authority->publish(status);
    spin(30ms);
  }

  void spin(std::chrono::milliseconds duration)
  {
    const auto end = std::chrono::steady_clock::now() + duration;
    while (std::chrono::steady_clock::now() < end) {
      executor.spin_some(10ms);
      std::this_thread::sleep_for(2ms);
    }
  }

  // Odometry for a car at route distance `s` (the odom frame is the map frame shifted by 5 m in x).
  void drive_to(double s, std::int64_t stamp_ns)
  {
    const auto point = path->at(s);
    nav_msgs::msg::Odometry message;
    message.header.stamp = rclcpp::Time(stamp_ns);
    message.header.frame_id = "odom";
    message.child_frame_id = "base_link";
    message.pose.pose.position.x = point.x - 5.0;
    message.pose.pose.position.y = point.y;
    message.pose.pose.orientation.z = std::sin(point.yaw / 2.0);
    message.pose.pose.orientation.w = std::cos(point.yaw / 2.0);
    odometry->publish(message);
    spin(30ms);
  }

  // A valid lane whose centre is the line `offset_m` to the car's right, seen at `stamp_ns`.
  void see_lane(double offset_m, std::int64_t stamp_ns)
  {
    uamc_interfaces::msg::LaneObservation message;
    message.valid = true;
    message.path.header.stamp = rclcpp::Time(stamp_ns);
    message.path.header.frame_id = "base_link";
    for (double x = 0.25; x <= 0.75 + 1e-9; x += 0.05) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = x;
      pose.pose.position.y = -offset_m;
      message.path.poses.push_back(pose);
    }
    lane->publish(message);
    spin(30ms);
  }

  void cross(const std::string & id, std::int64_t stamp_ns)
  {
    LandmarkEvent event;
    event.header.stamp = rclcpp::Time(stamp_ns);
    event.header.frame_id = "base_link";
    event.landmark_id = id;
    event.event = LandmarkEvent::EVENT_CROSSED;
    event.meta.valid = true;
    event.meta.source = event.meta.SOURCE_TRUTH;
    event.ahead_valid = true;
    event.ahead_variance_m2 = 0.0004;
    landmarks->publish(event);
    spin(30ms);
  }

  std::shared_ptr<uamc_localization::CourseMatcher> matcher;
  std::shared_ptr<rclcpp::Node> peer;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<AuthorityStatusV2>::SharedPtr authority;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry;
  rclcpp::Publisher<LandmarkEvent>::SharedPtr landmarks;
  rclcpp::Publisher<uamc_interfaces::msg::LaneObservation>::SharedPtr lane;
  rclcpp::Subscription<RouteProgress>::SharedPtr progress_sub;
  rclcpp::Subscription<tf2_msgs::msg::TFMessage>::SharedPtr tf_sub;
  std::vector<RouteProgress> progress;
  std::vector<geometry_msgs::msg::TransformStamped> transforms;
  std::shared_ptr<const uamc_course::ArcLengthPath> path;
  std::unique_ptr<uamc_localization::LandmarkIndex> localizer_index;
};

class MatcherNode : public ::testing::Test
{
protected:
  static void SetUpTestSuite() {rclcpp::init(0, nullptr);}
  static void TearDownTestSuite() {rclcpp::shutdown();}
};

TEST_F(MatcherNode, PublishesRouteProgressAndMapToOdomAndSnapsAtALandmark)
{
  Rig rig("start_route");
  const double line_s = rig.localizer_index->find("sl_junction_south")->s_m.front();
  std::int64_t t = 1'000'000'000;
  // The car drives to the stop line; its odometry is 0.08 m short of the line's position.
  double s = 0.0;
  rig.drive_to(s, t);
  while (s < line_s - 0.08) {
    s += 0.05;
    t += 100'000'000;
    rig.drive_to(s, t);
  }
  ASSERT_FALSE(rig.progress.empty());
  EXPECT_EQ(rig.progress.back().header.frame_id, "map");
  EXPECT_EQ(rig.progress.back().status, RouteProgress::ACQUIRING);
  EXPECT_EQ(rig.progress.back().route_id, "route");
  EXPECT_FALSE(rig.progress.back().edge_id.empty());
  EXPECT_EQ(rig.progress.back().course_revision, "r2");

  rig.cross("sl_junction_south", t);
  rig.drive_to(s + 0.05, t + 100'000'000);
  const auto & after = rig.progress.back();
  EXPECT_EQ(after.status, RouteProgress::LOCALISED);
  EXPECT_EQ(after.snaps_accepted, 1U);
  EXPECT_EQ(after.correction_landmark_id, "sl_junction_south");
  EXPECT_NEAR(after.route_s_m, line_s + 0.05, 0.05);
  EXPECT_GT(after.correction_stamp.sec + after.correction_stamp.nanosec, 0U);

  ASSERT_FALSE(rig.transforms.empty());
  bool found = false;
  for (const auto & transform : rig.transforms) {
    if (transform.header.frame_id == "map" && transform.child_frame_id == "odom") {
      found = true;
    }
  }
  EXPECT_TRUE(found);
}

TEST_F(MatcherNode, AWrongDeclaredStartIsRejectedAtTheFirstSnapAndReported)
{
  // The task says start_junction (node 51, about 1.6 m along) but the car is at the route start.
  Rig rig("start_junction");
  const double line_s = rig.localizer_index->find("sl_junction_south")->s_m.front();
  std::int64_t t = 1'000'000'000;
  rig.drive_to(0.0, t);
  ASSERT_FALSE(rig.progress.empty());
  // The declared start is where the first drawn node is; the odometry says the car is at 0.
  double s = 0.0;
  while (s < line_s) {
    s += 0.05;
    t += 100'000'000;
    rig.drive_to(s, t);
  }
  rig.cross("sl_junction_south", t);
  rig.drive_to(s + 0.05, t + 100'000'000);
  const auto & last = rig.progress.back();
  EXPECT_EQ(last.status, RouteProgress::LOST);
  EXPECT_EQ(last.snaps_rejected, 1U);
  EXPECT_EQ(last.snaps_accepted, 0U);
  EXPECT_NE(last.reason.find("rejected"), std::string::npos);
}

TEST_F(MatcherNode, NoOdometryIsCountedBeforeArmAndTheRunStartsFromTheDeclaredStartAtArm)
{
  Rig rig("start_route", /*arm_now=*/false);
  std::int64_t t = 1'000'000'000;
  // The car is driven about before Arm: nothing is counted and nothing is published as a pose.
  for (double s = 0.0; s <= 2.0; s += 0.1) {
    t += 100'000'000;
    rig.drive_to(s, t);
  }
  ASSERT_FALSE(rig.progress.empty());
  EXPECT_EQ(rig.progress.back().status, RouteProgress::UNINITIALISED);
  EXPECT_NE(rig.progress.back().reason.find("armed"), std::string::npos);
  EXPECT_TRUE(rig.transforms.empty());
  // Armed at route distance 2.0 m: the run starts from the declared start (s = 0 on the route)
  // however far the odometry has already read.
  rig.arm("arm-1");
  t += 100'000'000;
  rig.drive_to(2.0, t);
  t += 100'000'000;
  rig.drive_to(2.5, t);
  EXPECT_EQ(rig.progress.back().status, RouteProgress::ACQUIRING);
  EXPECT_NEAR(rig.progress.back().route_s_m, 0.5, 0.05);
  EXPECT_FALSE(rig.transforms.empty());
}

TEST_F(MatcherNode, ANewArmStartsASecondRunAndTheSameArmDoesNot)
{
  Rig rig("start_route");
  const double line_s = rig.localizer_index->find("sl_junction_south")->s_m.front();
  std::int64_t t = 1'000'000'000;
  rig.drive_to(0.0, t);
  double s = 0.0;
  while (s < line_s) {
    s += 0.05;
    t += 100'000'000;
    rig.drive_to(s, t);
  }
  rig.cross("sl_junction_south", t);
  rig.drive_to(s + 0.05, t + 100'000'000);
  t += 100'000'000;
  ASSERT_EQ(rig.progress.back().snaps_accepted, 1U);
  const double first_run_s = rig.progress.back().route_s_m;
  EXPECT_GT(first_run_s, 1.0);

  // The authority repeats its status while armed: the same arm is the same run.
  rig.arm("arm-1");
  t += 100'000'000;
  rig.drive_to(s + 0.10, t);
  EXPECT_EQ(rig.progress.back().snaps_accepted, 1U);
  EXPECT_NEAR(rig.progress.back().route_s_m, first_run_s + 0.05, 0.05);

  // A new arm identity is a second run: the estimate is rebuilt from the declared start, and
  // distance driven since is counted from there (the odometry is not reset between runs).
  rig.arm("arm-2");
  t += 100'000'000;
  rig.drive_to(s + 0.15, t);
  t += 100'000'000;
  rig.drive_to(s + 0.65, t);
  EXPECT_EQ(rig.progress.back().status, RouteProgress::ACQUIRING);
  EXPECT_EQ(rig.progress.back().snaps_accepted, 0U);
  EXPECT_NEAR(rig.progress.back().route_s_m, 0.5, 0.05);
}

TEST_F(MatcherNode, WithoutAnAuthorityTheRunStartsAtTheFirstOdometry)
{
  Rig rig("start_route", /*arm_now=*/false, /*start_on_arm=*/false);
  std::int64_t t = 1'000'000'000;
  rig.drive_to(3.0, t);
  t += 100'000'000;
  rig.drive_to(3.5, t);
  EXPECT_EQ(rig.progress.back().status, RouteProgress::ACQUIRING);
  EXPECT_NEAR(rig.progress.back().route_s_m, 0.5, 0.05);
}

TEST_F(MatcherNode, NoDeclaredStartMeansUninitialisedWithAReason)
{
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"graph_file", kData + "/Competition_track_graph.graphml"},
      {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
      {"route_start_id", "start_route"},
      {"route_via", std::vector<std::string>{"318", "333"}},
      {"route_to", "227"},
        {"route_min_radius_m", 0.411},
    });
  auto matcher = std::make_shared<uamc_localization::CourseMatcher>(options);
  EXPECT_EQ(matcher->localizer().progress().status, uamc_localization::Status::Uninitialised);
}

TEST_F(MatcherNode, ARouteWithALandmarkGapLongerThanTheDeadReckoningLimitIsRefusedByName)
{
  // S-23: the Intermediate route's longest gap is sl_ring_318 (8.22 m) to sl_junction_north (17.68 m).
  rclcpp::NodeOptions options;
  options.parameter_overrides({
      {"graph_file", kData + "/Competition_track_graph.graphml"},
      {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
      {"start_id", "start_route"},
      {"route_start_id", "start_route"},
      {"route_via", std::vector<std::string>{"318", "333"}},
      {"route_to", "227"},
      {"route_min_radius_m", 0.411},
      {"dead_reckoning_after_m", 9.0},
    });
  try {
    std::make_shared<uamc_localization::CourseMatcher>(options);
    FAIL() << "a 9.46 m landmark gap was accepted with a 9.0 m limit";
  } catch (const std::runtime_error & error) {
    const std::string what = error.what();
    EXPECT_NE(what.find("8.22 to 17.68"), std::string::npos) << what;
    EXPECT_NE(what.find("dead_reckoning_after_m is 9.0"), std::string::npos) << what;
  }
  options.parameter_overrides().back() = rclcpp::Parameter("dead_reckoning_after_m", 13.0);
  EXPECT_NO_THROW(std::make_shared<uamc_localization::CourseMatcher>(options));
}

TEST_F(MatcherNode, OnlyATaskThatDeclaresTheLaneReadsIt)
{
  const auto options_for = [](const std::string & task) {
      rclcpp::NodeOptions options;
      std::vector<rclcpp::Parameter> overrides{
        {"graph_file", kData + "/Competition_track_graph.graphml"},
        {"overlay_file", kData + "/practice_intermediate_section_overlay.yaml"},
        {"start_id", "start_route"},
        {"route_start_id", "start_route"},
        {"route_via", std::vector<std::string>{"318", "333"}},
        {"route_to", "227"},
        {"route_min_radius_m", 0.411}};
      if (!task.empty()) {overrides.emplace_back("task", task);}
      options.parameter_overrides(overrides);
      return options;
    };
  auto peer = std::make_shared<rclcpp::Node>("matcher_lane_peer");
  auto lane = peer->create_publisher<uamc_interfaces::msg::LaneObservation>("/perception/lane", 5);
  {
    auto matcher = std::make_shared<uamc_localization::CourseMatcher>(options_for("intermediate"));
    EXPECT_EQ(lane->get_subscription_count(), 1U);
  }
  {
    auto matcher = std::make_shared<uamc_localization::CourseMatcher>(options_for(""));
    EXPECT_EQ(lane->get_subscription_count(), 0U);
  }
}

TEST_F(MatcherNode, TheLaneOnASpanSetsTheSidewaysOffsetOnTheRouteProgress)
{
  Rig rig("start_route", true, true, "intermediate");
  std::int64_t t = 1'000'000'000;
  double s = 0.0;
  rig.drive_to(s, t);
  while (s < 4.0) {
    s += 0.05;
    t += 100'000'000;
    rig.drive_to(s, t);
  }
  rig.see_lane(0.05, t);
  rig.drive_to(s + 0.05, t + 100'000'000);
  const auto & after = rig.progress.back();
  EXPECT_TRUE(after.d_valid);
  EXPECT_NEAR(after.d_m, 0.05, 0.01);
}

}  // namespace
