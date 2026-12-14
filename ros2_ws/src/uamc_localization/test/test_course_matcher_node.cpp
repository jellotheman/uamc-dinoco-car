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
  explicit Rig(const std::string & declared_start, bool arm_now = true, bool start_on_arm = true)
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
    matcher = std::make_shared<uamc_localization::CourseMatcher>(options);
    peer = std::make_shared<rclcpp::Node>("matcher_test_peer");
    authority = peer->create_publisher<AuthorityStatusV2>("/authority/status", 10);
    odometry = peer->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", rclcpp::SensorDataQoS());
    landmarks = peer->create_publisher<LandmarkEvent>("/perception/landmarks", 20);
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
  void arm(const std::string & arm_id, std::int64_t stamp_ns = 0)
  {
    AuthorityStatusV2 status;
    status.header.stamp = rclcpp::Time(stamp_ns);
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

  void camera_landmark(
    const std::string & id, std::uint8_t kind, double ahead, std::int64_t stamp_ns)
  {
    LandmarkEvent event;
    event.header.stamp = rclcpp::Time(stamp_ns);
    event.header.frame_id = "base_link";
    event.landmark_id = id;
    event.kind = kind;
    event.meta.valid = true;
    event.meta.source = event.meta.SOURCE_CAMERA;
    event.ahead_valid = true;
    event.ahead_m = ahead;
    event.lateral_m = 0.3;
    event.ahead_variance_m2 = 0.004;
    landmarks->publish(event);
    spin(30ms);
  }

  std::shared_ptr<uamc_localization::CourseMatcher> matcher;
  std::shared_ptr<rclcpp::Node> peer;
  rclcpp::executors::SingleThreadedExecutor executor;
  rclcpp::Publisher<AuthorityStatusV2>::SharedPtr authority;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry;
  rclcpp::Publisher<LandmarkEvent>::SharedPtr landmarks;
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

TEST_F(MatcherNode, CameraSignNeedsPostArmHistoryAndAnAdvancingAcquisitionStamp)
{
  Rig rig("start_route", false);
  const std::string id = "sign_crosswalk_junction_south";
  const double ahead = rig.localizer_index->find(id)->s_m.front();
  const auto t = rig.matcher->now().nanoseconds() - 300'000'000;
  const auto camera = [&](auto stamp) {rig.camera_landmark(id, LandmarkEvent::KIND_SIGN, ahead, stamp);};
  rig.drive_to(0, t);
  camera(t);
  EXPECT_EQ(rig.matcher->localizer().progress().snaps_accepted, 0u);
  rig.arm("arm-1", t + 50'000'000);
  rig.drive_to(0, t + 70'000'000);
  camera(t + 40'000'000);
  camera(t + 60'000'000);
  EXPECT_EQ(rig.matcher->localizer().progress().status, uamc_localization::Status::Acquiring);
  camera(t + 70'000'000);
  ASSERT_EQ(rig.matcher->localizer().progress().snaps_accepted, 1u);
  EXPECT_EQ(rig.matcher->localizer().progress().status, uamc_localization::Status::Localised);
  camera(t + 70'000'000);
  EXPECT_EQ(rig.matcher->localizer().progress().snaps_accepted, 1u);
  rig.arm("arm-2", t + 80'000'000);
  rig.drive_to(0, t + 90'000'000);
  camera(t + 70'000'000);
  EXPECT_EQ(rig.matcher->localizer().progress().status, uamc_localization::Status::Acquiring);
}

TEST_F(MatcherNode, SignThenBayCorrectTheirVisitsWithoutMeasuringLateralPose)
{
  Rig rig("start_route", false);
  const std::string sign = "sign_crosswalk_junction_south";
  const std::string bay = "bay_s2";
  const double sign_s = rig.localizer_index->find(sign)->s_m.front();
  const double bay_s = rig.localizer_index->find(bay)->s_m.front();
  rig.arm("arm-1", rig.matcher->now().nanoseconds());
  auto t = rig.matcher->now().nanoseconds();
  rig.drive_to(0.0, t);
  rig.camera_landmark(sign, LandmarkEvent::KIND_SIGN, sign_s, t);
  ASSERT_EQ(rig.matcher->localizer().progress().correction_landmark_id, sign);
  for (double s = 0.20; s < bay_s - 0.60; s += 0.20) {
    rig.drive_to(s, rig.matcher->now().nanoseconds());
  }
  t = rig.matcher->now().nanoseconds();
  rig.drive_to(bay_s - 0.55, t);
  const auto before = rig.matcher->localizer().progress();
  rig.camera_landmark(bay, LandmarkEvent::KIND_BAY, 0.50, t);
  const auto after = rig.matcher->localizer().progress();
  EXPECT_EQ(after.correction_landmark_id, bay);
  EXPECT_EQ(after.snaps_accepted, 2u);
  EXPECT_NEAR(after.route_s_m, bay_s - 0.50, 0.15);
  EXPECT_FALSE(before.d_valid);
  EXPECT_FALSE(after.d_valid);
  EXPECT_FALSE(after.psi_valid);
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

}  // namespace
