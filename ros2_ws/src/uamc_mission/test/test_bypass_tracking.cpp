// The bypass's re-anchored tracking points through the reference adapter to a tracker:
// pure pursuit gives exactly the steering the bypass has always had, and the Nav2 host (RPP,
// 0.35 m lookahead) gives a steering of the same sign and about the same size on the same
// geometry. The bypass instance is a tracker of its own, apart from the lane's. CMake pins the
// ROS domain (93) and localhost-only discovery; the host's nodes use the default context.
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <fstream>
#include <memory>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_mission/bypass.hpp"
#include "uamc_mission/reference_adapter.hpp"
#include "uamc_tracking/lane_steering.hpp"
#include "uamc_tracking/tracker.hpp"

namespace uamc
{
namespace
{
using namespace std::chrono_literals;
constexpr const char * PURE_PURSUIT = "uamc_tracking/PurePursuitTracker";
constexpr const char * HOST = "uamc_tracking_nav2/Nav2ControllerTracker";
constexpr double WHEELBASE = 0.232;
constexpr double MAX_STEERING = 0.5;
constexpr double BYPASS_LOOKAHEAD = 0.35;
constexpr double LANE_LOOKAHEAD = 0.60;
// The vehicle is away from the odom origin, so a path read in the wrong frame would steer wrongly.
constexpr double X = 1.0, Y = 2.0, YAW = 0.3;

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
const auto * const environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

// Publishes odom -> base_link at 50 Hz with the current time.
class OdomTf
{
public:
  OdomTf()
  : node_(std::make_shared<rclcpp::Node>("bypass_tracking_tf")), broadcaster_(node_),
    thread_([this]() {
        while (!done_) {
          geometry_msgs::msg::TransformStamped transform;
          transform.header.stamp = node_->now();
          transform.header.frame_id = "odom";
          transform.child_frame_id = "base_link";
          transform.transform.translation.x = X;
          transform.transform.translation.y = Y;
          transform.transform.rotation.z = std::sin(YAW / 2.0);
          transform.transform.rotation.w = std::cos(YAW / 2.0);
          broadcaster_.sendTransform(transform);
          std::this_thread::sleep_for(20ms);
        }
      }) {}
  ~OdomTf()
  {
    done_ = true;
    thread_.join();
  }
  std::int64_t now_ns() {return node_->now().nanoseconds();}

private:
  rclcpp::Node::SharedPtr node_;
  tf2_ros::TransformBroadcaster broadcaster_;
  std::atomic<bool> done_{false};
  std::thread thread_;
};

OdomTf & odom_tf()
{
  static OdomTf tf;
  return tf;
}

// The host's parameters for an instance named `name`, as the launch writes them from trackers.yaml.
std::string host_parameters_file(const std::string & name)
{
  const auto path = "/tmp/uamc_bypass_tracking_" + name + ".yaml";
  std::ofstream(path) << "/tracker/" << name << R"(:
  ros__parameters:
    controller_class: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
    controller_name: FollowPath
    controller_frequency: 33.3
    min_tracking_speed: 0.05
    odometry_timeout_s: 0.35
    FollowPath:
      desired_linear_vel: 0.16
      use_velocity_scaled_lookahead_dist: false
      use_rotate_to_heading: false
      allow_reversing: false
      use_collision_detection: false
      use_cost_regulated_linear_velocity_scaling: false
      use_regulated_linear_velocity_scaling: true
      regulated_linear_scaling_min_radius: 0.425
      regulated_linear_scaling_min_speed: 0.10
      approach_velocity_scaling_dist: 0.05
      min_approach_linear_velocity: 0.05
      interpolate_curvature_after_goal: false
      transform_tolerance: 0.1
/tracker/)" << name << R"(_costmap:
  ros__parameters:
    global_frame: odom
    robot_base_frame: base_link
    rolling_window: true
    width: 3
    height: 3
    resolution: 0.1
    update_frequency: 10.0
    publish_frequency: 0.0
    initial_transform_timeout: 30.0
    footprint: "[[-0.1,-0.125],[0.3,-0.125],[0.3,0.125],[-0.1,0.125]]"
)";
  return path;
}

TrackerConfig bypass_config(const std::string & name, double lookahead, const std::string & file = {})
{
  return {name, WHEELBASE, lookahead, MAX_STEERING, 0.35, file};
}

std::shared_ptr<Tracker> ready_host(const TrackerConfig & config)
{
  odom_tf();
  auto tracker = load_tracker(HOST, config);
  const auto end = std::chrono::steady_clock::now() + 30s;
  // The host reports not ready as a pose-unavailable result until its costmap is active.
  ReferencePath probe;
  probe.stamp_ns = odom_tf().now_ns();
  probe.poses = {{X, Y, YAW}, {X + 0.5 * std::cos(YAW), Y + 0.5 * std::sin(YAW), YAW}};
  TrackerState state;
  state.stamp_ns = probe.stamp_ns;
  state.x = X;
  state.y = Y;
  state.yaw = YAW;
  state.speed_mps = 0.16;
  while (std::chrono::steady_clock::now() < end) {
    probe.stamp_ns = state.stamp_ns = odom_tf().now_ns();
    if (tracker->track(probe, 0.16, state).steering) {
      return tracker;
    }
    std::this_thread::sleep_for(50ms);
  }
  throw std::runtime_error("host did not become ready");
}

// The points a vehicle on the checked path sees at `progress_m` (the lane it observes there is the
// reference's expected alignment), shifted by `drift` as a live lane fit would.
std::vector<BodyPoint> bypass_points(double progress_m, LaneAlignment drift = {0.0, 0.0})
{
  const auto reference = BypassReference::make({0.0, 0.0}, std::tan(MAX_STEERING) / WHEELBASE);
  EXPECT_TRUE(reference);
  const auto expected = reference->expected_alignment(progress_m);
  EXPECT_TRUE(expected);
  const LaneAlignment lane{expected->center_y_m + drift.center_y_m, expected->yaw_rad + drift.yaw_rad};
  std::vector<BodyPoint> points;
  for (const auto & point : reference->tracking_points(progress_m, lane)) {
    points.push_back({point.x, point.y});
  }
  return points;
}

// Progress values along the departure, the plateau and the return of the 2.55 m candidate.
const double PROGRESS[] = {0.0, 0.3, 0.6, 1.0, 1.5, 1.8, 2.1, 2.4};

TEST(BypassTracking, PurePursuitThroughTheAdapterGivesExactlyTheBypassSteeringOfToday)
{
  auto tracker = load_tracker(PURE_PURSUIT, bypass_config("bypass", BYPASS_LOOKAHEAD));
  ASSERT_EQ(tracker->reference_frame(), ReferenceFrame::Body);
  ReferenceAdapter adapter(ReferenceFrame::Body, 0.35, nullptr);
  const TrackingLimits limits{WHEELBASE, BYPASS_LOOKAHEAD, MAX_STEERING};
  for (const double progress : PROGRESS) {
    for (const LaneAlignment drift : {LaneAlignment{0.0, 0.0}, LaneAlignment{-0.01, 0.03}}) {
      const auto points = bypass_points(progress, drift);
      ASSERT_FALSE(points.empty());
      // What the bypass has always done: the same points straight into lane_steering.
      const auto expected = lane_steering(points, limits,
        [](const BodyPoint & point) -> const BodyPoint & {return point;});
      ASSERT_TRUE(expected);
      const std::int64_t now = 5'000'000'000;
      const auto adapted = adapter.adapt(points, now, now);
      ASSERT_TRUE(adapted.path);
      TrackerState state;
      state.stamp_ns = now;
      const auto tracked = tracker->track(*adapted.path, 0.16, state);
      ASSERT_TRUE(tracked.steering) << "progress " << progress;
      EXPECT_EQ(tracked.steering->steering_rad, *expected) << "progress " << progress;
    }
  }
}

// An S-bend out (left, then right to straighten) and an S-bend back (right, then left).
TEST(BypassTracking, TheBypassSteersTheDepartureAndReturnBendsThroughTheAdapter)
{
  auto tracker = load_tracker(PURE_PURSUIT, bypass_config("bypass", BYPASS_LOOKAHEAD));
  ReferenceAdapter adapter(ReferenceFrame::Body, 0.35, nullptr);
  const auto steering = [&](double progress) {
      const auto adapted = adapter.adapt(bypass_points(progress), 1, 1);
      TrackerState state;
      state.stamp_ns = 1;
      return tracker->track(*adapted.path, 0.16, state).steering->steering_rad;
    };
  EXPECT_GT(steering(0.0), 0.05);   // leaving the lane to the left
  EXPECT_LT(steering(0.6), -0.05);  // straightening on the offset line
  EXPECT_LT(steering(1.8), -0.05);  // back towards the lane
  EXPECT_GT(steering(2.1), 0.05);   // straightening on the lane
  EXPECT_NEAR(steering(1.0), 0.0, 1e-3);  // on the plateau
}

TEST(BypassTracking, RppAtTheBypassLookaheadSteersTheSameWayAndAboutAsMuchAsPurePursuit)
{
  auto host = ready_host(bypass_config("bypass", BYPASS_LOOKAHEAD, host_parameters_file("bypass")));
  ASSERT_EQ(host->reference_frame(), ReferenceFrame::Odom);
  auto pursuit = load_tracker(PURE_PURSUIT, bypass_config("bypass", BYPASS_LOOKAHEAD));
  ReferenceAdapter body_adapter(ReferenceFrame::Body, 0.35, nullptr);
  ReferenceAdapter odom_adapter(ReferenceFrame::Odom, 0.35,
    [](std::int64_t) -> std::optional<OdomFromBody> {return OdomFromBody{X, Y, YAW};});
  int strong = 0;
  for (const double progress : PROGRESS) {
    const auto points = bypass_points(progress);
    const auto now = odom_tf().now_ns();
    TrackerState body;
    body.stamp_ns = now;
    const auto expected = pursuit->track(*body_adapter.adapt(points, now, now).path, 0.16, body);
    TrackerState state = body;
    state.x = X;
    state.y = Y;
    state.yaw = YAW;
    state.speed_mps = 0.16;
    const auto adapted = odom_adapter.adapt(points, now, now);
    ASSERT_TRUE(adapted.path);
    const auto tracked = host->track(*adapted.path, 0.16, state);
    ASSERT_TRUE(expected.steering && tracked.steering) << "progress " << progress;
    const double pp = expected.steering->steering_rad;
    const double rpp = tracked.steering->steering_rad;
    RecordProperty("progress_" + std::to_string(static_cast<int>(progress * 10)),
      std::to_string(pp) + " vs " + std::to_string(rpp));
    EXPECT_NEAR(rpp, pp, 0.02) << "progress " << progress;
    if (std::abs(pp) > 0.08) {
      ++strong;
      EXPECT_EQ(std::signbit(rpp), std::signbit(pp)) << "progress " << progress;
    }
  }
  EXPECT_GE(strong, 2);  // the table includes both bends
}

TEST(BypassTracking, TheBypassAndLaneInstancesAreSeparateTrackers)
{
  auto bypass = load_tracker(PURE_PURSUIT, bypass_config("bypass", BYPASS_LOOKAHEAD));
  auto lane = load_tracker(PURE_PURSUIT, bypass_config("lane", LANE_LOOKAHEAD));
  ASSERT_NE(bypass.get(), lane.get());
  // The same points reach different targets: the lookaheads differ.
  ReferenceAdapter adapter(ReferenceFrame::Body, 0.35, nullptr);
  const auto adapted = adapter.adapt(bypass_points(0.0), 1, 1);
  TrackerState state;
  state.stamp_ns = 1;
  EXPECT_NE(bypass->track(*adapted.path, 0.16, state).steering->steering_rad,
    lane->track(*adapted.path, 0.16, state).steering->steering_rad);
}

TEST(BypassTracking, TwoHostsRunAsNodesOfTheirOwn)
{
  auto lane = ready_host(bypass_config("lane", LANE_LOOKAHEAD, host_parameters_file("lane")));
  auto bypass = ready_host(bypass_config("bypass", BYPASS_LOOKAHEAD, host_parameters_file("bypass")));
  const auto probe = rclcpp::Node::make_shared("bypass_tracking_probe");
  std::this_thread::sleep_for(500ms);
  const auto names = probe->get_node_names();
  const auto has = [&](const char * name) {
      return std::find(names.begin(), names.end(), name) != names.end();
    };
  EXPECT_TRUE(has("/tracker/lane")) << "nodes missing /tracker/lane";
  EXPECT_TRUE(has("/tracker/bypass"));
  EXPECT_TRUE(has("/tracker/lane_costmap"));
  EXPECT_TRUE(has("/tracker/bypass_costmap"));
}
}  // namespace
}  // namespace uamc
