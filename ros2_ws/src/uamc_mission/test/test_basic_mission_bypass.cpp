// Deterministic integration tests for Basic bypass departure through the
// practice_mission_node seam with simulated ROS clock and sensor topics.
#include <cstdlib>
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <limits>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "builtin_interfaces/msg/time.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "basic_test_parameters.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/run_identity.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_mission/practice_mission.hpp"

namespace
{
// The ROS domain of this test's context: the one the isolated test runner picked for this run, or
// `fallback` when the binary is started by hand.
int test_domain_id(int fallback)
{
  const char * text = std::getenv("ROS_DOMAIN_ID");
  return (text != nullptr && *text != '\0') ? std::atoi(text) : fallback;
}
}  // namespace

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Drive = uamc_interfaces::action::DrivePractice;
using Authority = uamc_interfaces::msg::AuthorityStatusV2;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
// BasicStateV2 supplies the Basic phase numbers that TaskState.phase_id carries.
using Phase = uamc_interfaces::msg::BasicStateV2;
using BasicState = uamc_interfaces::msg::TaskState;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using ZoneObservation = uamc_interfaces::msg::ZoneObservation;
using ZoneState = uamc_interfaces::msg::ZoneState;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Scan = sensor_msgs::msg::LaserScan;
using Register = uamc_interfaces::srv::RegisterRun;
using Cancel = uamc_interfaces::srv::CancelRun;
using Complete = uamc_interfaces::srv::CompleteRun;
using Fault = uamc_interfaces::srv::FaultRun;
using GoalHandle = rclcpp_action::ClientGoalHandle<Drive>;

constexpr double PI = 3.14159265358979323846;
constexpr double LASER_X_M = 0.105;

builtin_interfaces::msg::Time make_stamp(std::int64_t ns)
{
  builtin_interfaces::msg::Time stamp;
  stamp.sec = static_cast<std::int32_t>(ns / 1000000000LL);
  stamp.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
  return stamp;
}

std::int64_t to_ns(const builtin_interfaces::msg::Time & stamp)
{
  return std::int64_t{stamp.sec} * 1000000000LL + stamp.nanosec;
}

class BasicAuthoritySim
{
public:
  explicit BasicAuthoritySim(rclcpp::Node::SharedPtr node)
  : node_(std::move(node)), session_("basic_bypass_session"), backend_("basic_bypass_backend")
  {
    status_ = node_->create_publisher<Authority>("/authority/status", 10);
    register_ = node_->create_service<Register>("/authority/register_run",
      [this](const Register::Request::SharedPtr request, Register::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        response->reply.accepted = true;
        response->reply.reason = "Start reserved";
        response->reply.session_id = session_;
        response->reply.arm_id = request->identity.arm_id;
        response->reply.revision = ++revision_;
        run_ = request->identity;
        publish_locked();
      });
    cancel_ = node_->create_service<Cancel>("/authority/cancel_run",
      [this](const Cancel::Request::SharedPtr request, Cancel::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        response->reply.session_id = session_;
        response->reply.revision = revision_;
        response->reply.arm_id = run_.arm_id;
        if (request->identity == run_ && !run_.run_id.empty()) {
          response->reply.accepted = true;
          response->reply.reason = "Stop accepted";
          revoke_locked(Drive::Result::CANCELLED, "Action cancellation");
        }
      });
    complete_ = node_->create_service<Complete>("/authority/complete_run",
      [this](const Complete::Request::SharedPtr request, Complete::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (request->identity == run_ && request->expected_revision == revision_) {
          response->reply.accepted = true;
          response->reply.reason = "Run completed";
          revoke_locked(Drive::Result::COMPLETED, request->reason);
        }
        response->reply.session_id = session_;
        response->reply.revision = revision_;
        response->reply.arm_id = run_.arm_id;
      });
    fault_ = node_->create_service<Fault>("/authority/fault_run",
      [this](const Fault::Request::SharedPtr request, Fault::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (request->identity == run_) {
          response->reply.accepted = true;
          response->reply.reason = "Run faulted";
          revoke_locked(Drive::Result::FAULTED, request->reason);
        }
        response->reply.session_id = session_;
        response->reply.revision = revision_;
        response->reply.arm_id = run_.arm_id;
      });
    publish();
  }

  std::string run_id() const
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return run_.run_id;
  }

  void publish()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_locked();
  }

private:
  void revoke_locked(std::uint8_t outcome, const std::string & reason)
  {
    revoked_run_ = run_.run_id;
    revoked_outcome_ = outcome;
    revoked_reason_ = reason;
    ++revision_;
    run_ = uamc_interfaces::msg::RunIdentity{};
    publish_locked();
  }

  void publish_locked()
  {
    Authority message;
    message.header.stamp = node_->now();
    message.identity.session_id = session_;
    message.identity.arm_id = run_.arm_id;
    message.identity.run_id = run_.run_id;
    message.revision = revision_;
    message.backend_session_id = backend_;
    message.ready = true;
    message.armed = true;
    message.permitted = false;
    message.faulted = revoked_outcome_ == Drive::Result::FAULTED;
    message.reason = "Mission hold";
    message.revoked_run_id = revoked_run_;
    message.revoked_outcome = revoked_outcome_;
    message.revoked_reason = revoked_reason_;
    status_->publish(message);
  }

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<Authority>::SharedPtr status_;
  rclcpp::Service<Register>::SharedPtr register_;
  rclcpp::Service<Cancel>::SharedPtr cancel_;
  rclcpp::Service<Complete>::SharedPtr complete_;
  rclcpp::Service<Fault>::SharedPtr fault_;
  mutable std::mutex mutex_;
  std::string session_;
  std::string backend_;
  std::uint64_t revision_{3};
  uamc_interfaces::msg::RunIdentity run_;
  std::string revoked_run_;
  std::uint8_t revoked_outcome_{0};
  std::string revoked_reason_;
};

class BasicMissionBypass : public testing::Test
{
protected:
  static void SetUpTestSuite()
  {
    rclcpp::InitOptions init;
    init.set_domain_id(test_domain_id(81));
    rclcpp::init(0, nullptr, init);
  }

  static void TearDownTestSuite()
  {
    if (rclcpp::ok()) {
      rclcpp::shutdown();
    }
  }

  virtual double standstill_dwell_s() const {return 0.06;}
  virtual double sensor_timeout_s() const {return 0.35;}

  void SetUp() override
  {
    auto mission_parameters = uamc::test::basic_session_parameters();
    mission_parameters.insert(mission_parameters.end(), {
      {"session_id", "basic_bypass_session"},
      {"wheelbase", 0.232}, {"max_steering", 0.5}, {"footprint_front", 0.30}, {"footprint_rear", 0.10},
      {"footprint_half_width", 0.125},
      {"task", "basic_heat"},
      {"sensor_timeout_s", sensor_timeout_s()},
      {"standstill_dwell_s", standstill_dwell_s()},
      {"use_sim_time", true}
    });
    auto mission_options = rclcpp::NodeOptions().parameter_overrides(mission_parameters);
    mission_ = uamc::make_practice_mission(mission_options);

    auto sim_options = rclcpp::NodeOptions().parameter_overrides({
      {"use_sim_time", true}
    });
    sim_node_ = std::make_shared<rclcpp::Node>("basic_bypass_sim", sim_options);
    sim_ = std::make_unique<BasicAuthoritySim>(sim_node_);

    clock_ = sim_node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    tf_static_ = sim_node_->create_publisher<tf2_msgs::msg::TFMessage>(
      "/tf_static", rclcpp::QoS(1).transient_local().reliable());
    lane_ = sim_node_->create_publisher<Lane>("/perception/lane", 5);
    course_ = sim_node_->create_publisher<CourseFeatures>("/perception/course_features", 5);
    occupancy_ = sim_node_->create_publisher<ZoneObservation>("/perception/zones", 5);
    scan_ = sim_node_->create_publisher<Scan>("/scan", rclcpp::SensorDataQoS());
    assessment_ = sim_node_->create_publisher<Assessment>("/perception/stopping", 10);
    motion_ = sim_node_->create_publisher<Motion>("/feedback/motion", 10);
    action_ = rclcpp_action::create_client<Drive>(sim_node_, "/mission/drive_practice");

    basic_state_sub_ = sim_node_->create_subscription<BasicState>("/mission/task_state", 20,
      [this](const BasicState & message) {
        std::lock_guard<std::mutex> lock(mutex_);
        states_.push_back(message);
      });

    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(
      rclcpp::ExecutorOptions{}, 4);
    executor_->add_node(mission_);
    executor_->add_node(sim_node_);
    spin_ = std::thread([this]() {executor_->spin();});

    ASSERT_TRUE(action_->wait_for_action_server(5s));

    // Seed /clock and static base_link -> laser_link transform, plus valid
    // initial sensor messages so handle_accepted at t=1.00s does not fault
    // for missing inputs before the test steps start.
    sim_ns_ = 1000000000LL;
    publish_clock(sim_ns_);
    publish_static_laser_tf(sim_ns_);
    ASSERT_TRUE(wait_until([&]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return !states_.empty() && to_ns(states_.back().header.stamp) >= sim_ns_;
    })) << "Mission did not receive initial /clock";
    sim_->publish();
    std::this_thread::sleep_for(30ms);
    publish_lane(sim_ns_);
    publish_course(sim_ns_, true, 0.50, false, 0.50);
    publish_scan(sim_ns_, -0.112);
    publish_straight_clear(sim_ns_);
    publish_occupancy(sim_ns_, sim_ns_, true, false);
    publish_motion(sim_ns_, 0.0);
    std::this_thread::sleep_for(30ms);

    Drive::Goal goal;
    goal.session_id = "basic_bypass_session";
    goal.task = "basic_heat";
    goal.arm_id = "basic-bypass-arm";
    auto future = action_->async_send_goal(goal);
    ASSERT_EQ(future.wait_for(2s), std::future_status::ready);
    goal_handle_ = future.get();
    ASSERT_NE(goal_handle_, nullptr);
    ASSERT_TRUE(wait_until([this]() {return !sim_->run_id().empty();}));
    run_id_ = sim_->run_id();
  }

  void TearDown() override
  {
    if (executor_) {
      executor_->cancel();
    }
    if (spin_.joinable()) {
      spin_.join();
    }
    executor_.reset();
    sim_.reset();
    goal_handle_.reset();
    action_.reset();
    basic_state_sub_.reset();
    clock_.reset();
    tf_static_.reset();
    lane_.reset();
    course_.reset();
    occupancy_.reset();
    scan_.reset();
    assessment_.reset();
    motion_.reset();
    sim_node_.reset();
    mission_.reset();
  }

  template<typename Predicate>
  bool wait_until(Predicate predicate, Clock::duration timeout = 2s)
  {
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(2ms);
    }
    return predicate();
  }

  void publish_clock(std::int64_t ns)
  {
    rosgraph_msgs::msg::Clock msg;
    msg.clock = make_stamp(ns);
    clock_->publish(msg);
  }

  void publish_static_laser_tf(std::int64_t ns)
  {
    geometry_msgs::msg::TransformStamped tf;
    tf.header.stamp = make_stamp(ns);
    tf.header.frame_id = "base_link";
    tf.child_frame_id = "laser_link";
    tf.transform.translation.x = LASER_X_M;
    tf.transform.rotation.w = 1.0;
    tf2_msgs::msg::TFMessage msg;
    msg.transforms.push_back(tf);
    tf_static_->publish(msg);
  }

  void publish_lane(std::int64_t ns, double center_y = 0.0, double yaw = 0.0)
  {
    Lane lane;
    lane.path.header.stamp = make_stamp(ns);
    lane.path.header.frame_id = "base_link";
    lane.path.poses.resize(11);
    const double slope = std::tan(yaw);
    for (std::size_t i = 0; i < lane.path.poses.size(); ++i) {
      const double x = 0.20 + 0.10 * static_cast<double>(i);
      lane.path.poses[i].pose.position.x = x;
      lane.path.poses[i].pose.position.y = center_y + slope * x;
      lane.path.poses[i].pose.orientation.w = 1.0;
    }
    lane.valid = true;
    lane_->publish(lane);
  }

  void publish_course(
    std::int64_t ns, bool stop_line = false, double stop_dist = 0.50,
    bool crosswalk = false, double crosswalk_dist = 0.50)
  {
    CourseFeatures features;
    features.header.stamp = make_stamp(ns);
    features.header.frame_id = "base_link";
    features.valid = true;
    features.stop_line_observed = stop_line;
    features.stop_line_distance_m = stop_dist;
    features.crosswalk_observed = crosswalk;
    features.crosswalk_distance_m = crosswalk_dist;
    course_->publish(features);
  }

  void publish_occupancy(
    std::int64_t ns, std::int64_t camera_ns,
    bool intersection = false, bool crosswalk = false)
  {
    ZoneObservation zones;
    zones.header.stamp = make_stamp(ns);
    zones.header.frame_id = "base_link";
    zones.meta.source = uamc_interfaces::msg::ObservationMeta::SOURCE_LIDAR;
    zones.meta.inputs.resize(2);
    zones.meta.inputs[0].stamp = make_stamp(camera_ns);
    zones.meta.inputs[1].stamp = make_stamp(ns);
    zones.meta.valid = true;
    for (const auto & [observed, id] : {std::pair{intersection, "test_intersection"},
        std::pair{crosswalk, "test_crosswalk"}})
    {
      if (observed) {
        ZoneState zone;
        zone.zone_id = id;
        zone.occupancy = ZoneState::CLEAR;
        zone.confidence = 1.0F;
        zone.coverage = 1.0F;
        zones.zones.push_back(zone);
      }
    }
    occupancy_->publish(zones);
  }

  void publish_scan(std::int64_t ns, double post_center_y)
  {
    Scan scan;
    scan.header.stamp = make_stamp(ns);
    scan.header.frame_id = "laser_link";
    scan.angle_min = static_cast<float>(-PI);
    scan.angle_increment = static_cast<float>(2.0 * PI / 959);
    scan.range_min = 0.05f;
    scan.range_max = 12.0f;
    scan.ranges.assign(960, std::numeric_limits<float>::infinity());
    for (std::size_t beam = 0; beam < scan.ranges.size(); ++beam) {
      const double bearing = scan.angle_min + beam * static_cast<double>(scan.angle_increment);
      const double cos_b = std::cos(bearing);
      const double sin_b = std::sin(bearing);
      if (cos_b <= 0.0 || sin_b >= 0.0) {
        continue;
      }
      const double near = std::max(
        (0.785 - LASER_X_M) / cos_b, (post_center_y + 0.007) / sin_b);
      const double far = std::min(
        (0.815 - LASER_X_M) / cos_b, (post_center_y - 0.007) / sin_b);
      if (near <= far) {
        scan.ranges[beam] = static_cast<float>(near);
      }
    }
    scan_->publish(scan);
  }

  void publish_straight_clear(std::int64_t ns)
  {
    Assessment msg;
    msg.header.stamp = make_stamp(ns);
    msg.header.frame_id = "base_link";
    msg.identity.session_id = "basic_bypass_session";
    msg.coverage = Assessment::CLEAR;
    msg.horizon_m = 0.80;
    assessment_->publish(msg);
  }

  void publish_straight_occupied(std::int64_t ns, double contact_m = 0.45)
  {
    Assessment msg;
    msg.header.stamp = make_stamp(ns);
    msg.header.frame_id = "base_link";
    msg.identity.session_id = "basic_bypass_session";
    msg.coverage = Assessment::OCCUPIED;
    msg.horizon_m = 0.80;
    msg.contact_travel_m = contact_m;
    msg.nearest_separation_m = contact_m;
    assessment_->publish(msg);
  }

  void publish_motion(std::int64_t ns, double speed_mps)
  {
    Motion motion;
    motion.header.stamp = make_stamp(ns);
    motion.header.frame_id = "base_link";
    motion.backend_session_id = "basic_bypass_backend";
    motion.valid = true;
    motion.speed_mps = speed_mps;
    motion_->publish(motion);
  }

  // Wait for subscriptions to process pending messages before advancing /clock,
  // then advance /clock and wait until PracticeMission::drive publishes TaskState.
  BasicState advance_tick_to(std::int64_t target_ns)
  {
    std::this_thread::sleep_for(15ms);
    sim_ns_ = target_ns;
    publish_clock(sim_ns_);
    BasicState result;
    const bool got = wait_until([&]() {
      std::lock_guard<std::mutex> lock(mutex_);
      for (auto it = states_.rbegin(); it != states_.rend(); ++it) {
        if (it->identity.run_id == run_id_ && to_ns(it->header.stamp) == target_ns) {
          result = *it;
          return true;
        }
      }
      return false;
    });
    if (!got) {
      std::lock_guard<std::mutex> lock(mutex_);
      std::string last = "none";
      if (!states_.empty()) {
        const auto & b = states_.back();
        last = "phase=" + std::to_string(b.phase_id) + " stamp=" +
          std::to_string(to_ns(b.header.stamp)) + " run=" + b.identity.run_id +
          " reason=" + b.reason;
      }
      ADD_FAILURE() << "Timed out waiting for TaskState at " << target_ns <<
        " (last: " << last << ")";
    }
    return result;
  }

  // Drive deterministically through StopIntersection and YieldCrosswalk up to
  // the WaitBypass entry tick (at standstill).
  BasicState reach_wait_bypass(bool clear_scan_on_entry = false)
  {
    const std::int64_t t_start = sim_ns_ + 20000000LL;
    publish_lane(t_start);
    publish_course(t_start, true, 0.50, false, 0.50);
    publish_scan(t_start, -0.112);
    publish_straight_clear(t_start);
    publish_occupancy(t_start, t_start, true, false);
    publish_motion(t_start, 0.0);
    auto state = advance_tick_to(t_start);
    EXPECT_EQ(state.phase_id, Phase::STOP_INTERSECTION);

    // Wait out standstill_dwell_s() at the stop line in 40ms steps.
    std::int64_t t = t_start;
    for (int step = 0; step < 20 && state.phase_id == Phase::STOP_INTERSECTION; ++step) {
      t += 40000000LL;
      publish_lane(t);
      publish_course(t, true, 0.50, false, 0.50);
      publish_scan(t, -0.112);
      publish_straight_clear(t);
      publish_occupancy(t, t, true, false);
      publish_motion(t, 0.0);
      state = advance_tick_to(t);
    }
    EXPECT_EQ(state.phase_id, Phase::APPROACH_CROSSWALK);

    // Advance progress past intersection exit (1.00m) to 1.04m.
    for (int step = 0; step < 5; ++step) {
      t += 80000000LL;
      publish_lane(t);
      publish_course(t, step == 0, 0.50, false, 0.50);
      publish_scan(t, -0.112);
      publish_straight_clear(t);
      if (step == 0) {
        publish_occupancy(t, t, true, false);
      }
      publish_motion(t, 2.6);
      state = advance_tick_to(t);
    }
    t += 80000000LL;
    publish_lane(t);
    publish_course(t, false, 0.50, true, 0.50);
    publish_scan(t, -0.112);
    publish_straight_clear(t);
    publish_occupancy(t, t, false, true);
    publish_motion(t, 0.0);
    state = advance_tick_to(t);
    EXPECT_EQ(state.phase_id, Phase::YIELD_CROSSWALK);

    // Wait out standstill_dwell_s() at the crosswalk in 40ms steps.
    for (int step = 0; step < 20 && state.phase_id == Phase::YIELD_CROSSWALK; ++step) {
      t += 40000000LL;
      publish_lane(t);
      publish_course(t, false, 0.50, true, 0.50);
      publish_scan(t, -0.112);
      publish_straight_clear(t);
      publish_occupancy(t, t, false, true);
      publish_motion(t, 0.0);
      state = advance_tick_to(t);
    }
    EXPECT_EQ(state.phase_id, Phase::APPROACH_OBSTRUCTION);

    // Advance progress past crosswalk exit (1.91m) to 2.08m.
    for (int step = 0; step < 5; ++step) {
      t += 80000000LL;
      publish_lane(t);
      publish_course(t, false, 0.50, step == 0, 0.50);
      publish_scan(t, -0.112);
      publish_straight_clear(t);
      if (step == 0) {
        publish_occupancy(t, t, false, true);
      }
      publish_motion(t, 2.6);
      state = advance_tick_to(t);
    }

    // Stop in front of the obstruction to enter WaitBypass.
    // Keep the entry scan earlier than standstill or blocked unless requested so
    // the test itself supplies the departure-proof pair at standstill.
    t += 80000000LL;
    const std::int64_t t_entry = t;
    publish_lane(t_entry);
    publish_course(t_entry, false, 0.50, false, 0.50);
    publish_scan(clear_scan_on_entry ? t_entry : (t_entry - 10000000LL),
      clear_scan_on_entry ? -0.112 : -0.046);
    publish_straight_occupied(clear_scan_on_entry ? t_entry : (t_entry - 10000000LL), 0.45);
    publish_motion(t_entry, 0.0);
    state = advance_tick_to(t_entry);
    EXPECT_EQ(state.phase_id, Phase::WAIT_BYPASS);
    EXPECT_TRUE(state.hold);
    return state;
  }

  rclcpp::Node::SharedPtr mission_;
  rclcpp::Node::SharedPtr sim_node_;
  std::unique_ptr<BasicAuthoritySim> sim_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_static_;
  rclcpp::Publisher<Lane>::SharedPtr lane_;
  rclcpp::Publisher<CourseFeatures>::SharedPtr course_;
  rclcpp::Publisher<ZoneObservation>::SharedPtr occupancy_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Assessment>::SharedPtr assessment_;
  rclcpp::Publisher<Motion>::SharedPtr motion_;
  rclcpp_action::Client<Drive>::SharedPtr action_;
  rclcpp::Subscription<BasicState>::SharedPtr basic_state_sub_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_;
  std::mutex mutex_;
  std::vector<BasicState> states_;
  GoalHandle::SharedPtr goal_handle_;
  std::string run_id_;
  std::int64_t sim_ns_{};
};

class BasicMissionBypassSlowDwell : public BasicMissionBypass
{
protected:
  double standstill_dwell_s() const override {return 0.40;}
  double sensor_timeout_s() const override {return 0.35;}
};

TEST_F(BasicMissionBypass, AsyncCameraDepartsUsingCompletePairNAndPublishesStampsByRole)
{
  const auto entry = reach_wait_bypass();
  const std::int64_t t_n = to_ns(entry.header.stamp) + 30000000LL;
  publish_lane(t_n);
  publish_course(t_n);
  publish_scan(t_n, -0.112);
  publish_straight_occupied(t_n, 0.45);
  publish_motion(t_n, 0.0);
  const auto wait_state = advance_tick_to(t_n);
  ASSERT_EQ(wait_state.phase_id, Phase::WAIT_BYPASS);
  EXPECT_TRUE(wait_state.hold);

  // Lane n+1 and clear scan n+1 arrive past dwell (t_n1 - t_n = 70ms >= 60ms)
  // without course_features n+1 or stopping n+1. Mission must depart using
  // complete fresh pair n, and the first BYPASS message must carry pair n's
  // candidate stamps.
  const std::int64_t t_n1 = t_n + 70000000LL;
  publish_lane(t_n1);
  publish_scan(t_n1, -0.112);
  publish_motion(t_n1, 0.0);
  const auto first_bypass = advance_tick_to(t_n1);
  ASSERT_EQ(first_bypass.phase_id, Phase::BYPASS) << first_bypass.reason;
  EXPECT_FALSE(first_bypass.hold);
  EXPECT_EQ(first_bypass.evidence_coverage, BasicState::COVERAGE_CLEAR);
  EXPECT_EQ(to_ns(first_bypass.sources[0].source.stamp), t_n);
  EXPECT_EQ(to_ns(first_bypass.sources[1].source.stamp), t_n);

  // Subsequent BYPASS publications carry the current course_features and scan
  // stamps rather than repeating the departure proof stamps.
  const std::int64_t t_n2 = t_n1 + 30000000LL;
  publish_lane(t_n2);
  publish_course(t_n2);
  publish_scan(t_n2, -0.112);
  publish_straight_occupied(t_n2, 0.45);
  publish_motion(t_n2, 0.05);
  const auto next_bypass = advance_tick_to(t_n2);
  ASSERT_EQ(next_bypass.phase_id, Phase::BYPASS) << next_bypass.reason;
  EXPECT_FALSE(next_bypass.hold);
  EXPECT_EQ(to_ns(next_bypass.sources[0].source.stamp), t_n2);
  EXPECT_EQ(to_ns(next_bypass.sources[1].source.stamp), t_n2);
}

TEST_F(BasicMissionBypass, NewerRawScanVetoesDeparture)
{
  const auto entry = reach_wait_bypass();
  const std::int64_t t_n = to_ns(entry.header.stamp) + 30000000LL;
  publish_lane(t_n);
  publish_course(t_n);
  publish_scan(t_n, -0.112);
  publish_straight_occupied(t_n, 0.45);
  publish_motion(t_n, 0.0);
  const auto wait_state = advance_tick_to(t_n);
  ASSERT_EQ(wait_state.phase_id, Phase::WAIT_BYPASS);
  EXPECT_EQ(wait_state.evidence_coverage, BasicState::COVERAGE_CLEAR);

  // A newer raw scan arrives past dwell (t_n1 - t_n = 70ms >= 60ms) and shows
  // the bypass path blocked before its straight assessment arrives. It must
  // veto departure even though pair n is clear and dwell is satisfied.
  const std::int64_t t_n1 = t_n + 70000000LL;
  publish_lane(t_n1);
  publish_course(t_n1);
  publish_scan(t_n1, -0.046);
  publish_motion(t_n1, 0.0);
  const auto vetoed = advance_tick_to(t_n1);
  EXPECT_EQ(vetoed.phase_id, Phase::WAIT_BYPASS);
  EXPECT_TRUE(vetoed.hold);
  EXPECT_NE(vetoed.evidence_coverage, BasicState::COVERAGE_CLEAR);
}

TEST_F(BasicMissionBypassSlowDwell, MissingAndStalePairsStayHeld)
{
  const auto entry = reach_wait_bypass();
  const std::int64_t t_entry = to_ns(entry.header.stamp);

  // Missing matching course_features for the new still lane/scan ticks:
  // entry scan was before standstill, so no complete still pair exists.
  const std::int64_t t_missing = t_entry + 40000000LL;
  publish_lane(t_missing);
  publish_scan(t_missing, -0.112);
  publish_straight_occupied(t_missing, 0.45);
  publish_motion(t_missing, 0.0);
  const auto held_missing = advance_tick_to(t_missing);
  EXPECT_EQ(held_missing.phase_id, Phase::WAIT_BYPASS);
  EXPECT_TRUE(held_missing.hold);

  // Supply one complete clear pair while standstill dwell is not yet met.
  const std::int64_t t_pair = t_entry + 80000000LL;
  publish_lane(t_pair);
  publish_course(t_pair);
  publish_scan(t_pair, -0.112);
  publish_straight_occupied(t_pair, 0.45);
  publish_motion(t_pair, 0.0);
  const auto held_dwell = advance_tick_to(t_pair);
  EXPECT_EQ(held_dwell.phase_id, Phase::WAIT_BYPASS);
  EXPECT_TRUE(held_dwell.hold);

  // Advance past sensor_timeout_s (0.35s) and standstill_dwell_s (0.40s) with
  // skewed lane/course (t_cam) and scan/straight (t_scan) > pair_skew_s (0.10s).
  // Top-level sensors stay current so the mission does not fault, while pair
  // t_pair has expired and the skewed pair cannot depart.
  const std::int64_t t_cam = t_entry + 280000000LL;
  publish_lane(t_cam);
  publish_course(t_cam);
  publish_motion(t_cam, 0.0);
  ASSERT_EQ(advance_tick_to(t_cam).phase_id, Phase::WAIT_BYPASS);

  const std::int64_t t_scan = t_entry + 440000000LL;
  publish_scan(t_scan, -0.112);
  publish_straight_occupied(t_scan, 0.45);
  publish_motion(t_scan, 0.0);
  const auto held_stale = advance_tick_to(t_scan);
  EXPECT_EQ(held_stale.phase_id, Phase::WAIT_BYPASS);
  EXPECT_TRUE(held_stale.hold);
}
}  // namespace
