// The practice mission steering through the Nav2 controller host, end to end:
// an odom-frame tracker takes the adapted lane path, /odometry/filtered and the
// odom -> base_link transform, and its steering reaches /drive/request. The
// host is loaded by class name from uamc_tracking_nav2. CMake pins the ROS
// domain (90) and localhost-only discovery; the test uses the default context
// because the host's nodes do.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "diagnostic_msgs/msg/diagnostic_array.hpp"
#include "gtest/gtest.h"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "basic_test_parameters.hpp"
#include "uamc_mission/practice_mission.hpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Drive = uamc_interfaces::action::DrivePractice;
using Authority = uamc_interfaces::msg::AuthorityStatusV2;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using Fault = uamc_interfaces::srv::FaultRun;
using Lane = uamc_interfaces::msg::LaneObservation;
using Scan = sensor_msgs::msg::LaserScan;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Register = uamc_interfaces::srv::RegisterRun;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Status = uamc_interfaces::msg::MissionStatusV2;

constexpr const char * SESSION = "nav2_host_session";
constexpr const char * BACKEND = "nav2_host_backend";
// The robot is away from the odom origin, so a path that were read in the wrong
// frame would steer wrongly.
constexpr double X = 1.0, Y = 2.0, YAW = 0.3;

// The host's parameters for a host named `lane` (mission's tracker name), as
// the launch will write them from trackers.yaml.
const char * PARAMETERS = R"(
/tracker/lane:
  ros__parameters:
    controller_class: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
    controller_name: FollowPath
    controller_frequency: 33.3
    min_tracking_speed: 0.05
    FollowPath:
      desired_linear_vel: 0.16
      use_rotate_to_heading: false
      allow_reversing: false
      use_collision_detection: false
      use_cost_regulated_linear_velocity_scaling: false
      regulated_linear_scaling_min_radius: 0.425
      regulated_linear_scaling_min_speed: 0.10
      approach_velocity_scaling_dist: 0.05
/tracker/lane_costmap:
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
/tracker/bypass:
  ros__parameters:
    controller_class: nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController
    controller_name: FollowPath
    controller_frequency: 33.3
    min_tracking_speed: 0.05
    FollowPath:
      desired_linear_vel: 0.16
      use_rotate_to_heading: false
      allow_reversing: false
      use_collision_detection: false
      use_cost_regulated_linear_velocity_scaling: false
      regulated_linear_scaling_min_radius: 0.425
      regulated_linear_scaling_min_speed: 0.10
      approach_velocity_scaling_dist: 0.05
/tracker/bypass_costmap:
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

class RclcppEnvironment : public ::testing::Environment
{
public:
  void SetUp() override {rclcpp::init(0, nullptr);}
  void TearDown() override {rclcpp::shutdown();}
};
const auto * const environment = ::testing::AddGlobalTestEnvironment(new RclcppEnvironment);

class MissionWithHost : public ::testing::Test
{
protected:
  virtual const char * task() const {return "obstacle_stop";}
  // Further mission parameters, for a fixture that selects the bypass tracker too.
  virtual std::vector<rclcpp::Parameter> extra_parameters(const std::string &) const {return {};}

  void SetUp() override
  {
    const std::string file = "/tmp/uamc_mission_nav2_host_params.yaml";
    std::ofstream(file) << PARAMETERS;
    std::vector<rclcpp::Parameter> overrides{
      {"session_id", SESSION}, {"task", task()},
      {"wheelbase", 0.232}, {"max_steering", 0.5}, {"footprint_front", 0.30}, {"footprint_rear", 0.10},
      {"footprint_half_width", 0.125}, {"tracker", "uamc_tracking_nav2/Nav2ControllerTracker"},
      {"tracker_parameters_file", file}};
    // The Basic session's numbers (read by the Basic task only).
    for (auto & parameter : uamc::test::basic_session_parameters()) {
      overrides.push_back(std::move(parameter));
    }
    for (auto & parameter : extra_parameters(file)) {
      overrides.push_back(std::move(parameter));
    }
    auto options = rclcpp::NodeOptions().parameter_overrides(overrides);
    mission_ = uamc::make_practice_mission(options);
    node_ = std::make_shared<rclcpp::Node>("nav2_host_test_peer");
    broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(node_);
    register_ = node_->create_service<Register>("/authority/register_run",
      [this](const Register::Request::SharedPtr request, Register::Response::SharedPtr response) {
        response->reply.accepted = true;
        response->reply.session_id = SESSION;
        response->reply.arm_id = request->identity.arm_id;
        std::lock_guard<std::mutex> lock(mutex_);
        response->reply.revision = ++revision_;
        run_ = request->identity;
      });
    fault_ = node_->create_service<Fault>("/authority/fault_run",
      [this](const Fault::Request::SharedPtr request, Fault::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (request->identity == run_) {
          response->reply.accepted = true;
          revoked_run_ = run_.run_id;
          revoked_reason_ = request->reason;
          ++revision_;
          run_ = uamc_interfaces::msg::RunIdentity{};
        }
        response->reply.session_id = SESSION;
        response->reply.arm_id = request->identity.arm_id;
        response->reply.revision = revision_;
      });
    authority_ = node_->create_publisher<Authority>("/authority/status", 10);
    lane_ = node_->create_publisher<Lane>("/perception/lane", 5);
    motion_ = node_->create_publisher<Motion>("/feedback/motion", 10);
    course_ = node_->create_publisher<CourseFeatures>("/perception/course_features", 5);
    scan_ = node_->create_publisher<Scan>("/scan", rclcpp::SensorDataQoS());
    stopping_ = node_->create_publisher<Assessment>("/perception/stopping", 10);
    odometry_ = node_->create_publisher<nav_msgs::msg::Odometry>("/odometry/filtered", 10);
    requests_ = node_->create_subscription<Request>("/drive/request", 10,
      [this](const Request & request) {
        std::lock_guard<std::mutex> lock(mutex_);
        last_request_ = request;
        ++request_count_;
      });
    records_ = node_->create_subscription<uamc_interfaces::msg::DecisionRecord>(
      "/mission/decision_record", 50,
      [this](const uamc_interfaces::msg::DecisionRecord & record) {
        std::lock_guard<std::mutex> lock(mutex_);
        records_seen_.push_back(record);
      });
    statuses_ = node_->create_subscription<Status>("/mission/status", 10,
      [this](const Status & status) {
        std::lock_guard<std::mutex> lock(mutex_);
        reason_ = status.reason;
        phase_ = status.phase;
        status_run_ = status.identity.run_id;
      });
    action_ = rclcpp_action::create_client<Drive>(node_, "/mission/drive_practice");
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions(), 4);
    executor_->add_node(mission_);
    executor_->add_node(node_);
    spin_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(action_->wait_for_action_server(5s));
  }

  void TearDown() override
  {
    executor_->cancel();
    spin_.join();
    executor_.reset();
    mission_.reset();
  }

  // One round of fresh inputs: the transform, the odometry (stamped `odometry_age`
  // ago), a lane whose points bend `bend` m per m^2, a measured speed.
  void publish_inputs(double bend, std::chrono::nanoseconds odometry_age = 0ns)
  {
    const auto now = node_->now();
    geometry_msgs::msg::TransformStamped transform;
    transform.header.stamp = now - rclcpp::Duration(transform_age_);
    transform.header.frame_id = "odom";
    transform.child_frame_id = "base_link";
    transform.transform.translation.x = X;
    transform.transform.translation.y = Y;
    transform.transform.rotation.z = std::sin(YAW / 2.0);
    transform.transform.rotation.w = std::cos(YAW / 2.0);
    broadcaster_->sendTransform(transform);

    nav_msgs::msg::Odometry odometry;
    odometry.header.stamp = now - rclcpp::Duration(odometry_age);
    odometry.header.frame_id = "odom";
    odometry.child_frame_id = "base_link";
    odometry.pose.pose.position.x = X;
    odometry.pose.pose.position.y = Y;
    odometry.pose.pose.orientation = transform.transform.rotation;
    odometry.twist.twist.linear.x = 0.16;
    odometry_->publish(odometry);

    Lane lane;
    lane.path.header.stamp = now - rclcpp::Duration(40ms);
    lane.path.header.frame_id = "base_link";
    for (double x = 0.35; x <= 1.0001; x += 0.05) {
      geometry_msgs::msg::PoseStamped pose;
      pose.pose.position.x = x;
      pose.pose.position.y = bend * x * x;
      pose.pose.orientation.w = 1.0;
      lane.path.poses.push_back(pose);
    }
    lane.valid = lane_valid_;
    if (publish_lane_) {
      lane_->publish(lane);
    }
    if (basic_evidence_) {
      publish_basic_evidence(now);
    }

    Motion motion;
    motion.header.stamp = now;
    motion.header.frame_id = "base_link";
    motion.backend_session_id = BACKEND;
    motion.valid = true;
    motion.speed_mps = 0.16;
    motion_->publish(motion);

    Authority authority;
    authority.header.stamp = now;
    authority.identity.session_id = SESSION;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      authority.identity.arm_id = run_.arm_id;
      authority.identity.run_id = run_.run_id;
      authority.revision = revision_;
      authority.revoked_run_id = revoked_run_;
      authority.revoked_reason = revoked_reason_;
      authority.revoked_outcome = revoked_run_.empty() ? 0 : Drive::Result::FAULTED;
      authority.faulted = !revoked_run_.empty();
    }
    authority.backend_session_id = BACKEND;
    authority.ready = true;
    authority.armed = true;
    authority_->publish(authority);
  }

  // What the Basic course needs besides the lane: a valid camera course with no marks in view,
  // and a clear scan with its straight assessment. Nothing for it to stop at, so it just drives.
  void publish_basic_evidence(const rclcpp::Time & now)
  {
    CourseFeatures features;
    features.header.stamp = now;
    features.header.frame_id = "base_link";
    features.valid = true;
    course_->publish(features);

    Scan scan;
    scan.header.stamp = now;
    scan.header.frame_id = "laser_link";
    scan.angle_min = -3.0f;
    scan.angle_increment = 0.1f;
    scan.range_min = 0.05f;
    scan.range_max = 12.0f;
    scan.ranges.assign(60, std::numeric_limits<float>::infinity());
    scan_->publish(scan);

    Assessment assessment;
    assessment.header.stamp = now;
    assessment.header.frame_id = "base_link";
    assessment.identity.session_id = SESSION;
    assessment.coverage = Assessment::CLEAR;
    assessment.horizon_m = 0.80;
    stopping_->publish(assessment);
  }

  template<typename Predicate>
  bool pump_until(double bend, Predicate predicate, std::chrono::nanoseconds odometry_age = 0ns,
    Clock::duration timeout = 20s)
  {
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
      publish_inputs(bend, odometry_age);
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(20ms);
    }
    return false;
  }

  double steering()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return last_request_.command.drive.steering_angle;
  }
  std::string reason()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return reason_;
  }
  std::string phase()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return phase_;
  }
  std::string status_run()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return status_run_;
  }
  bool faulted()
  {
    return phase().rfind("fault", 0) == 0;
  }
  // The decision records received so far whose first proposal came from `handler`.
  std::vector<uamc_interfaces::msg::DecisionRecord> records_from(const std::string & handler)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    std::vector<uamc_interfaces::msg::DecisionRecord> found;
    for (const auto & record : records_seen_) {
      if (!record.proposals.empty() && record.proposals.front().handler_id == handler) {
        found.push_back(record);
      }
    }
    return found;
  }
  int request_count()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return request_count_;
  }

  rclcpp::Node::SharedPtr mission_;
  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> broadcaster_;
  rclcpp::Service<Register>::SharedPtr register_;
  rclcpp::Publisher<Authority>::SharedPtr authority_;
  rclcpp::Publisher<Lane>::SharedPtr lane_;
  rclcpp::Publisher<Motion>::SharedPtr motion_;
  rclcpp::Publisher<CourseFeatures>::SharedPtr course_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Assessment>::SharedPtr stopping_;
  rclcpp::Service<Fault>::SharedPtr fault_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odometry_;
  rclcpp::Subscription<Request>::SharedPtr requests_;
  rclcpp::Subscription<Status>::SharedPtr statuses_;
  rclcpp::Subscription<uamc_interfaces::msg::DecisionRecord>::SharedPtr records_;
  rclcpp_action::Client<Drive>::SharedPtr action_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_;
  std::mutex mutex_;
  uamc_interfaces::msg::RunIdentity run_;
  Request last_request_;
  std::vector<uamc_interfaces::msg::DecisionRecord> records_seen_;
  std::string reason_;
  std::string phase_;
  std::string status_run_;
  std::string revoked_run_;
  std::string revoked_reason_;
  std::uint64_t revision_{3};
  // What the lane publisher does: whether it publishes at all, and whether it says valid.
  bool publish_lane_{true};
  bool lane_valid_{true};
  bool basic_evidence_{false};
  std::chrono::nanoseconds transform_age_{0ns};
  int request_count_{0};
};

TEST_F(MissionWithHost, SteersThroughTheHostAndSaysWhyItCannot)
{
  Drive::Goal goal;
  goal.session_id = SESSION;
  goal.task = "obstacle_stop";
  goal.arm_id = "nav2-host-arm";
  auto future = action_->async_send_goal(goal);
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  ASSERT_NE(future.get(), nullptr);

  // A lane bending left steers left, within the clamp; the request is the
  // mission's, with its source unchanged.
  ASSERT_TRUE(pump_until(0.3, [this]() {return request_count() > 0 && steering() > 0.05;}))
    << "reason: " << reason();
  EXPECT_LE(steering(), 0.5);
  {
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(last_request_.source, "lane_tracker");
  }
  // A lane bending right steers right: the odom path is read in the right frame.
  ASSERT_TRUE(pump_until(-0.3, [this]() {return steering() < -0.05;}));
  EXPECT_GE(steering(), -0.5);

  // Odometry older than sensor_timeout_s is distrusted: no steering, and the
  // reason says so.
  ASSERT_TRUE(pump_until(0.3, [this]() {return reason().rfind("Cannot track: ", 0) == 0;}, 1s))
    << "reason: " << reason();
  EXPECT_EQ(reason(), "Cannot track: odometry not trusted");
  const int stalled = request_count();
  pump_until(0.3, []() {return false;}, 1s, 400ms);
  EXPECT_EQ(request_count(), stalled);

  // Fresh odometry again: tracking resumes and the status goes back.
  ASSERT_TRUE(pump_until(0.3, [this]() {return reason() == "Tracking camera lane";}))
    << "reason: " << reason();
  EXPECT_TRUE(pump_until(0.3, [this, stalled]() {return request_count() > stalled;}));
}

// Image stamps fall between odometry samples: one a few milliseconds newer than the newest
// transform is placed with that transform, one well ahead of it is refused.
TEST_F(MissionWithHost, PlacesAnImageStampJustAheadOfTheNewestTransform)
{
  Drive::Goal goal;
  goal.session_id = SESSION;
  goal.task = "obstacle_stop";
  goal.arm_id = "nav2-lead-arm";
  auto future = action_->async_send_goal(goal);
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  ASSERT_NE(future.get(), nullptr);

  // The lane is stamped 40 ms ago, so the newest transform is 10 ms older than it.
  transform_age_ = 50ms;
  ASSERT_TRUE(pump_until(0.3, [this]() {
      return steering() > 0.05 && reason() == "Tracking camera lane";
    })) << "reason: " << reason();
  // Held for a while, so a transform that was merely late would show.
  pump_until(0.3, []() {return false;}, 0ns, 500ms);
  EXPECT_EQ(reason(), "Tracking camera lane");

  // 200 ms ahead of the newest transform is a gap, not jitter.
  transform_age_ = 240ms;
  ASSERT_TRUE(pump_until(0.3, [this]() {
      return reason() == "Cannot track: odom to base_link transform unavailable at image stamp";
    })) << "reason: " << reason();
}

// On the car, the mission distrusts odometry unless the bridge's IMU and wheel topic-status
// diagnostics are OK and recent (`required_diagnostics`). The sim configures none.
class MissionWithDiagnostics : public MissionWithHost
{
protected:
  static constexpr const char * IMU = "vehicle_link: imu topic status";
  static constexpr const char * WHEEL = "vehicle_link: wheel topic status";

  virtual bool configured() const {return true;}

  std::vector<rclcpp::Parameter> extra_parameters(const std::string &) const override
  {
    if (!configured()) {
      return {};
    }
    return {
      {"required_diagnostics", std::vector<std::string>{IMU, WHEEL}},
      {"diagnostics_max_age_s", 0.5}};
  }

  void SetUp() override
  {
    MissionWithHost::SetUp();
    diagnostics_ = node_->create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  }

  void publish_diagnostics()
  {
    if (!diagnostics_on_) {
      return;
    }
    diagnostic_msgs::msg::DiagnosticArray array;
    array.header.stamp = node_->now();
    const std::pair<const char *, unsigned char> statuses[] = {
      {IMU, imu_level_}, {WHEEL, wheel_level_}};
    for (const auto & [name, level] : statuses) {
      diagnostic_msgs::msg::DiagnosticStatus status;
      status.name = name;
      status.level = level;
      array.status.push_back(status);
    }
    diagnostics_->publish(array);
  }

  bool pump_diagnostics_until(const std::function<bool()> & predicate,
    Clock::duration timeout = 20s)
  {
    return pump_until(0.3, [this, &predicate]() {
        publish_diagnostics();
        return predicate();
      }, 0ns, timeout);
  }

  void start_run()
  {
    Drive::Goal goal;
    goal.session_id = SESSION;
    goal.task = "obstacle_stop";
    goal.arm_id = "nav2-diag-arm";
    auto future = action_->async_send_goal(goal);
    ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
    ASSERT_NE(future.get(), nullptr);
  }

  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr diagnostics_;
  bool diagnostics_on_{true};
  unsigned char imu_level_{0};
  unsigned char wheel_level_{0};
};

TEST_F(MissionWithDiagnostics, DistrustsOdometryUntilBothStatusesAreOkAndSaysWhich)
{
  start_run();
  // No diagnostics yet: nothing is steered and the reason names the first missing status.
  diagnostics_on_ = false;
  ASSERT_TRUE(pump_diagnostics_until([this]() {return reason().rfind("Cannot track: odometry not trusted", 0) == 0;}))
    << "reason: " << reason();
  EXPECT_EQ(reason(),
    std::string("Cannot track: odometry not trusted: diagnostic '") + IMU + "' not received");
  EXPECT_EQ(request_count(), 0);

  // Both OK: tracking starts.
  diagnostics_on_ = true;
  ASSERT_TRUE(pump_diagnostics_until([this]() {
      return reason() == "Tracking camera lane" && steering() > 0.05;
    })) << "reason: " << reason();

  // A WARN wheel stream distrusts, and the reason names it.
  wheel_level_ = 1;
  ASSERT_TRUE(pump_diagnostics_until([this]() {return reason().rfind("Cannot track: odometry not trusted", 0) == 0;}))
    << "reason: " << reason();
  EXPECT_EQ(reason(),
    std::string("Cannot track: odometry not trusted: diagnostic '") + WHEEL + "' is WARN");
  const int stalled = request_count();
  pump_diagnostics_until([]() {return false;}, 400ms);
  EXPECT_EQ(request_count(), stalled);

  // Recovery.
  wheel_level_ = 0;
  ASSERT_TRUE(pump_diagnostics_until([this]() {return reason() == "Tracking camera lane";}))
    << "reason: " << reason();
  EXPECT_TRUE(pump_diagnostics_until([this, stalled]() {return request_count() > stalled;}));

  // Diagnostics that stop arriving age out.
  diagnostics_on_ = false;
  ASSERT_TRUE(pump_diagnostics_until([this]() {return reason().rfind("Cannot track: odometry not trusted", 0) == 0;}))
    << "reason: " << reason();
  EXPECT_NE(reason().find("is too old"), std::string::npos) << reason();
}

// Without `required_diagnostics` (the default) /diagnostics is not consulted: an ERROR status
// changes nothing, so the sim and current launches behave as before.
class MissionWithoutDiagnosticGate : public MissionWithDiagnostics
{
protected:
  bool configured() const override {return false;}
};

TEST_F(MissionWithoutDiagnosticGate, IgnoresDiagnostics)
{
  start_run();
  imu_level_ = 2;
  wheel_level_ = 2;
  ASSERT_TRUE(pump_diagnostics_until([this]() {
      return reason() == "Tracking camera lane" && steering() > 0.05;
    })) << "reason: " << reason();
}

// Basic faults at once on a missing steering. The host is not ready for the first moments of a
// run, so Basic holds until the tracker has steered once rather than faulting.
class BasicMissionWithHost : public MissionWithHost
{
protected:
  const char * task() const override {return "basic_heat";}
};

TEST_F(BasicMissionWithHost, HoldsWhileTheTrackerHasNotYetSteered)
{
  Drive::Goal goal;
  goal.session_id = SESSION;
  goal.task = "basic_heat";
  goal.arm_id = "nav2-basic-arm";
  pump_until(0.3, []() {return false;}, 1s, 300ms);
  auto future = action_->async_send_goal(goal);
  ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
  ASSERT_NE(future.get(), nullptr);

  // Odometry too old to trust: no steering yet. The course would fault; mission holds.
  ASSERT_TRUE(pump_until(0.3, [this]() {return reason() == "Cannot track: odometry not trusted";},
    1s))
    << "reason: " << reason() << " phase: " << phase();
  pump_until(0.3, []() {return false;}, 1s, 600ms);
  EXPECT_EQ(reason(), "Cannot track: odometry not trusted");
  EXPECT_NE(phase(), "faulted");
  {
    std::lock_guard<std::mutex> lock(mutex_);
    EXPECT_EQ(last_request_.command.drive.speed, 0.0);
  }

  // Once it steers, a missing steering is evidence lost again (the course has no features here,
  // so it faults on those).
  ASSERT_TRUE(pump_until(0.3, [this]() {return phase().rfind("fault", 0) == 0;}))
    << "reason: " << reason() << " phase: " << phase();
}

// Basic with the evidence it needs to keep driving (a clear course and scan, nothing to stop at),
// so that what the course does with the lane steering is the only thing under test. The startup
// hold is short so its deadline can be reached.
class BasicDrivingWithHost : public MissionWithHost
{
protected:
  const char * task() const override {return "basic_heat";}
  std::vector<rclcpp::Parameter> extra_parameters(const std::string &) const override
  {
    return {{"basic_stop_search_limit_m", 100.0}, {"tracker_startup_hold_s", 1.5}};
  }
  void SetUp() override
  {
    MissionWithHost::SetUp();
    basic_evidence_ = true;
  }

  // Sensors are streaming before a run starts, as on the car: Basic faults on missing motion.
  void start_run(const char * arm, std::chrono::nanoseconds odometry_age = 0ns)
  {
    pump_until(0.3, []() {return false;}, odometry_age, 300ms);
    Drive::Goal goal;
    goal.session_id = SESSION;
    goal.task = "basic_heat";
    goal.arm_id = arm;
    auto future = action_->async_send_goal(goal);
    ASSERT_EQ(future.wait_for(5s), std::future_status::ready);
    const auto handle = future.get();
    ASSERT_NE(handle, nullptr);
    // The run id is the goal's id, as the mission builds it. The registered identity the peer
    // keeps (run_) is cleared the moment mission faults the run, which can already have happened.
    started_run_ = rclcpp_action::to_string(handle->get_goal_id());
  }

  // Driving on the lane, the course not faulting, for long enough to know it is steady.
  void drive_steadily()
  {
    ASSERT_TRUE(pump_until(0.3, [this]() {return steering() > 0.05 && request_count() > 0;}))
      << "reason: " << reason() << " phase: " << phase();
    pump_until(0.3, []() {return false;}, 0ns, 300ms);
    ASSERT_FALSE(faulted()) << "reason: " << reason() << " phase: " << phase();
  }

  void pump_for(std::chrono::milliseconds time, std::chrono::nanoseconds odometry_age = 0ns)
  {
    pump_until(0.3, []() {return false;}, odometry_age, time);
  }

  std::string started_run_;   // the id of the run the last start_run() began
};

// One bad tick is not lost evidence. The tracker has steered, then odometry goes stale for less
// than the sensor timeout: the course keeps the last steering and goes on driving.
TEST_F(BasicDrivingWithHost, HoldsThroughATransientTrackerFailure)
{
  start_run("transient-arm");
  drive_steadily();

  pump_for(120ms, 1s);
  EXPECT_FALSE(faulted()) << "reason: " << reason();

  const int held = request_count();
  pump_for(400ms);
  EXPECT_FALSE(faulted()) << "reason: " << reason();
  EXPECT_GT(request_count(), held + 5);
  EXPECT_GT(steering(), 0.05);
}

// A failure that outlasts the sensor timeout is evidence lost, as on lane_steering.
TEST_F(BasicDrivingWithHost, FaultsWhenTheTrackerFailureOutlastsTheHold)
{
  start_run("persistent-arm");
  drive_steadily();

  pump_for(100ms, 1s);
  EXPECT_FALSE(faulted()) << "still inside the hold: " << reason();
  ASSERT_TRUE(pump_until(0.3, [this]() {return faulted();}, 1s, 2s))
    << "reason: " << reason() << " phase: " << phase();
}

// The hold covers a lane that is fresh and valid. Once the lane says invalid the tracker failure
// is no longer one bad tick but evidence lost, and the course faults now, not at the hold's end.
TEST_F(BasicDrivingWithHost, DoesNotHoldOnAnInvalidLane)
{
  start_run("invalid-arm");
  drive_steadily();

  pump_for(80ms, 1s);
  ASSERT_FALSE(faulted()) << "reason: " << reason();
  lane_valid_ = false;
  // The hold would last about 270 ms more.
  EXPECT_TRUE(pump_until(0.3, [this]() {return faulted();}, 1s, 150ms))
    << "reason: " << reason() << " phase: " << phase();
}

// Same for a lane that has gone stale: the course faults when the lane does, not up to a sensor
// timeout later on the strength of an old steering.
TEST_F(BasicDrivingWithHost, DoesNotHoldOnAStaleLane)
{
  start_run("stale-arm");
  drive_steadily();

  // The lane stops. It is current for about 310 ms after its last message.
  publish_lane_ = false;
  pump_for(180ms);
  ASSERT_FALSE(faulted()) << "reason: " << reason();
  // Odometry fails too: this tick's failure is not the lane's staleness. The hold would reach
  // about 530 ms after the lane stopped; the lane's own limit is about 310 ms.
  EXPECT_TRUE(pump_until(0.3, [this]() {return faulted();}, 1s, 230ms))
    << "reason: " << reason() << " phase: " << phase();
}

// The tracker that has never steered gets a deadline: a run whose tracker never becomes ready
// faults, with the reason, instead of holding at zero speed for ever.
TEST_F(BasicDrivingWithHost, FaultsWhenTheStartupHoldReachesItsDeadline)
{
  start_run("startup-arm", 1s);
  ASSERT_TRUE(pump_until(0.3, [this]() {return reason() == "Cannot track: odometry not trusted";},
    1s))
    << "reason: " << reason() << " phase: " << phase();
  pump_for(800ms, 1s);
  EXPECT_FALSE(faulted()) << "reason: " << reason();
  ASSERT_TRUE(pump_until(0.3, [this]() {return phase() == "faulted";}, 1s, 3s))
    << "reason: " << reason() << " phase: " << phase();
  EXPECT_NE(reason().find("odometry not trusted"), std::string::npos) << reason();

  // Every active tick is recorded, including the ticks the car holds before any handler runs:
  // a `run` proposal carrying the reason, then the one that faults the run.
  const auto records = records_from("run");
  ASSERT_GT(records.size(), 5u);
  EXPECT_TRUE(records.front().hold);
  EXPECT_EQ(records.front().task_id, "basic_heat");
  EXPECT_EQ(records.front().proposals.front().reason.rfind("Cannot track:", 0), 0u)
    << records.front().proposals.front().reason;
  EXPECT_NE(records.back().reason.find("Tracker not ready at the startup deadline"),
    std::string::npos) << records.back().reason;
}

// A run after a failed run starts clean: it does not inherit the previous run's cannot-track
// state. With the camera gone, the second run faults like any Basic run would.
TEST_F(BasicDrivingWithHost, ANewRunDoesNotInheritAFailedRunsHold)
{
  start_run("first-arm");
  drive_steadily();
  ASSERT_TRUE(pump_until(0.3, [this]() {return phase() == "faulted";}, 1s, 3s))
    << "reason: " << reason() << " phase: " << phase();

  // The camera is gone for good: no lane is current by the time the second run starts.
  publish_lane_ = false;
  pump_for(500ms);
  start_run("second-arm");
  const std::string run = started_run_;
  ASSERT_FALSE(run.empty());
  ASSERT_TRUE(pump_until(0.3, [this, &run]() {
      return status_run() == run && phase() == "faulted";
    }, 0ns, 4s))
    << "reason: " << reason() << " phase: " << phase() << " run: " << run << " status run: " << status_run();
  EXPECT_EQ(reason(), "Required camera course or lane evidence lost");
}

// The bypass is a tracker of its own: selecting the host for it starts a second host beside the
// lane's, as nodes `/tracker/bypass` and `/tracker/bypass_costmap`.
class BasicMissionWithBothHosts : public MissionWithHost
{
protected:
  const char * task() const override {return "basic_heat";}
  std::vector<rclcpp::Parameter> extra_parameters(const std::string & file) const override
  {
    return {{"bypass_tracker", "uamc_tracking_nav2/Nav2ControllerTracker"},
      {"bypass_tracker_parameters_file", file}};
  }
};

TEST_F(BasicMissionWithBothHosts, RunsTheBypassHostApartFromTheLaneHost)
{
  std::vector<std::string> names;
  const auto end = Clock::now() + 20s;
  const auto has = [&](const char * name) {
      return std::find(names.begin(), names.end(), name) != names.end();
    };
  while (Clock::now() < end) {
    names = node_->get_node_names();
    if (has("/tracker/lane") && has("/tracker/bypass")) {
      break;
    }
    std::this_thread::sleep_for(100ms);
  }
  EXPECT_TRUE(has("/tracker/lane"));
  EXPECT_TRUE(has("/tracker/lane_costmap"));
  EXPECT_TRUE(has("/tracker/bypass"));
  EXPECT_TRUE(has("/tracker/bypass_costmap"));
}
}  // namespace
