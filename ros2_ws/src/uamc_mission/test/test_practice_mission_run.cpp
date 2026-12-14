// Integration runs for the practice mission node against a simulated motion
// authority: the ROS action status must agree with the run result that the
// authority status confirms, whatever the order of cancellation and fault.
#include <cstdlib>
#include <cmath>
#include <algorithm>
#include <chrono>
#include <cstddef>
#include <cstdint>
#include <future>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include "gtest/gtest.h"
#include "rclcpp/rclcpp.hpp"
#include "action_msgs/srv/cancel_goal.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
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
// The ROS domain this test's context uses: the one the test runner gave this process (the
// isolated runner picks a free one per run, so that parallel tests never meet), or `fallback`
// when the binary is started by hand.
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
using Lane = uamc_interfaces::msg::LaneObservation;
using MissionStatus = uamc_interfaces::msg::MissionStatusV2;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Register = uamc_interfaces::srv::RegisterRun;
using Cancel = uamc_interfaces::srv::CancelRun;
using Complete = uamc_interfaces::srv::CompleteRun;
using Fault = uamc_interfaces::srv::FaultRun;
using GoalHandle = rclcpp_action::ClientGoalHandle<Drive>;

enum class CancelReply {Accept, HoldFirst};

// A stand-in motion authority: it registers runs, answers terminal requests
// on request, and publishes the status a real authority would retain.
class AuthoritySim
{
public:
  explicit AuthoritySim(rclcpp::Node::SharedPtr node)
  : node_(std::move(node)), session_("mission_run_session"), backend_("mission_run_backend")
  {
    status_ = node_->create_publisher<Authority>("/authority/status", 10);
    register_ = node_->create_service<Register>("/authority/register_run",
      [this](const Register::Request::SharedPtr request, Register::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        response->reply.accepted = true;
        response->reply.reason = "Start reserved, waiting for mission intent";
        response->reply.session_id = session_;
        response->reply.arm_id = request->identity.arm_id;
        response->reply.revision = ++revision_;
        run_ = request->identity;
        publish_locked();
      });
    cancel_ = node_->create_service<Cancel>("/authority/cancel_run",
      [this](const std::shared_ptr<rmw_request_id_t> header,
        const Cancel::Request::SharedPtr request) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++cancel_requests_;
        auto response = std::make_shared<Cancel::Response>();
        response->reply.session_id = session_;
        response->reply.revision = revision_;
        response->reply.arm_id = run_.arm_id;
        if (request->identity == run_ && !run_.run_id.empty()) {
          response->reply.accepted = true;
          response->reply.reason = "Stop accepted";
          if (cancel_reply_ == CancelReply::HoldFirst && !held_response_) {
            held_header_ = *header;
            held_response_ = response;
            return;
          }
        } else {
          response->reply.reason = "Cancellation targets an obsolete run";
        }
        // An accepted service reply does not publish a revocation.
        cancel_->send_response(*header, *response);
      });
    complete_ = node_->create_service<Complete>("/authority/complete_run",
      [this](const Complete::Request::SharedPtr request, Complete::Response::SharedPtr response) {
        std::lock_guard<std::mutex> lock(mutex_);
        ++complete_requests_;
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
        ++fault_requests_;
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

  void set_cancel_reply(CancelReply mode) {std::lock_guard<std::mutex> lock(mutex_); cancel_reply_ = mode;}
  int cancel_requests() const {std::lock_guard<std::mutex> lock(mutex_); return cancel_requests_;}
  int fault_requests() const {std::lock_guard<std::mutex> lock(mutex_); return fault_requests_;}
  int complete_requests() const {std::lock_guard<std::mutex> lock(mutex_); return complete_requests_;}
  std::string run_id() const {std::lock_guard<std::mutex> lock(mutex_); return run_.run_id;}

  // Authority can revoke a run itself (backend loss, operator Stop) while
  // a mission terminal request is still unanswered.
  void revoke(uint8_t outcome, const std::string & reason)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    revoke_locked(outcome, reason);
  }

  // Deliver a reply to the original service request after it is obsolete.
  void answer_held_cancel(bool accepted)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ASSERT_TRUE(held_response_ != nullptr);
    held_response_->reply.accepted = accepted;
    held_response_->reply.reason =
      accepted ? "Stop accepted" : "Cancellation targets an obsolete run";
    const auto response = held_response_;
    held_response_.reset();
    cancel_->send_response(held_header_, *response);
  }

  void publish()
  {
    std::lock_guard<std::mutex> lock(mutex_);
    publish_locked();
  }

private:
  void revoke_locked(uint8_t outcome, const std::string & reason)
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
    // Authority clears the arm when it revokes; the retained result travels
    // in revoked_run_id/revoked_outcome.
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
  uint8_t revoked_outcome_{0};
  std::string revoked_reason_;
  CancelReply cancel_reply_{CancelReply::Accept};
  Cancel::Response::SharedPtr held_response_;
  rmw_request_id_t held_header_{};
  int cancel_requests_{0};
  int fault_requests_{0};
  int complete_requests_{0};
};

// The session parameters the mission runs with; the route rules are the launch's `route_rules`.
std::vector<rclcpp::Parameter> mission_overrides(bool signal)
{
  return {{"session_id", "mission_run_session"},
    {"wheelbase", 0.232}, {"max_steering", 0.5}, {"footprint_front", 0.30}, {"footprint_rear", 0.10},
    {"footprint_half_width", 0.125}, {"sensor_timeout_s", 0.15},
    {"standstill_dwell_s", 0.20},
    {"task", signal ? "signal_junction" : "obstacle_stop"},
    {"graph_file", std::string(UAMC_COURSE_DATA_DIR) + "/Competition_track_graph.graphml"},
    {"overlay_file", std::string(UAMC_COURSE_DATA_DIR) + "/practice_intermediate_section_overlay.yaml"},
    {"route_start_id", "start_route"}, {"route_via", std::vector<std::string>{"318", "333"}},
    {"route_to", "227"}, {"route_min_radius_m", 0.411}, {"route_spacing_m", 0.05},
    {"crosswalk_release_window_m", 1.5}, {"crosswalk_full_stop", true}, {"route_margin_m", 0.15},
    {"route_lane_max_age_s", 0.10}, {"route_lane_entry_margin_m", 0.20},
    {"route_lane_exit_margin_m", 0.50}};
}

class PracticeMissionRun : public testing::Test
{
protected:
  virtual bool signal_task() const {return false;}

  void SetUp() override
  {
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init;
    init.set_domain_id(test_domain_id(79));
    context_->init(0, nullptr, init);
    auto options = rclcpp::NodeOptions().context(context_).parameter_overrides(
      mission_overrides(signal_task()));
    mission_ = uamc::make_practice_mission(options);
    sim_node_ = std::make_shared<rclcpp::Node>("authority_sim", options);
    sim_ = std::make_unique<AuthoritySim>(sim_node_);
    action_ = rclcpp_action::create_client<Drive>(sim_node_, "/mission/drive_practice");
    lane_ = sim_node_->create_publisher<Lane>("/perception/lane", 5);
    if (signal_task()) {
      speed_ = 0.0;  // The real vehicle is stationary during startup hold.
      route_ = sim_node_->create_publisher<uamc_interfaces::msg::RouteProgress>("/localization/route_progress", 5);
      signals_ = sim_node_->create_publisher<uamc_interfaces::msg::SignalObservation>("/perception/signals", 5);
      zones_ = sim_node_->create_publisher<uamc_interfaces::msg::ZoneObservation>("/perception/zones", 5);
      tf_ = std::make_unique<tf2_ros::TransformBroadcaster>(sim_node_);
      request_sub_ = sim_node_->create_subscription<uamc_interfaces::msg::DriveRequestV2>(
        "/drive/request", 10, [this](const uamc_interfaces::msg::DriveRequestV2 & request) {
          std::lock_guard<std::mutex> lock(mutex_);
          requests_.push_back(request);
        });
    }
    assessment_ = sim_node_->create_publisher<Assessment>("/perception/stopping", 10);
    motion_ = sim_node_->create_publisher<Motion>("/feedback/motion", 10);
    status_sub_ = sim_node_->create_subscription<MissionStatus>("/mission/status", 10,
      [this](const MissionStatus & message) {
        std::lock_guard<std::mutex> lock(mutex_);
        latest_status_ = message;
      });
    result_sub_ = sim_node_->create_subscription<MissionStatus>("/mission/result",
      rclcpp::QoS(10).transient_local(),
      [this](const MissionStatus & message) {
        if (message.outcome != 0) {
          std::lock_guard<std::mutex> lock(mutex_);
          recorded_results_.push_back(message);
        }
      });

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::MultiThreadedExecutor>(executor_options, 4);
    executor_->add_node(mission_);
    executor_->add_node(sim_node_);
    spin_ = std::thread([this]() {executor_->spin();});
    ASSERT_TRUE(action_->wait_for_action_server(5s));
    sim_->publish();
  }

  void TearDown() override
  {
    if (executor_) {executor_->cancel();}
    if (spin_.joinable()) {
      spin_.join();
    }
    if (context_) {context_->shutdown("test finished");}
  }

  // Pump fresh sensor inputs while waiting for a condition.
  template<typename Predicate>
  bool pump_until(Predicate predicate, Clock::duration timeout = 2s)
  {
    const auto end = Clock::now() + timeout;
    while (Clock::now() < end) {
      publish_inputs();
      if (predicate()) {
        return true;
      }
      std::this_thread::sleep_for(10ms);
    }
    publish_inputs();
    return predicate();
  }

  // A valid straight lane path in base_link with a configured obstacle.
  void publish_inputs()
  {
    const auto now = sim_node_->now();
    if (signal_task()) {
      geometry_msgs::msg::TransformStamped map_odom;
      map_odom.header.stamp = now;
      map_odom.header.frame_id = "map";
      map_odom.child_frame_id = "odom";
      map_odom.transform.rotation.w = 1.0;
      geometry_msgs::msg::TransformStamped odom_body;
      odom_body.header.stamp = now;
      odom_body.header.frame_id = "odom";
      odom_body.child_frame_id = "base_link";
      odom_body.transform.translation.x = 15.296;
      odom_body.transform.translation.y = 2.240;
      odom_body.transform.rotation.z = std::sin(1.536 / 2.0);
      odom_body.transform.rotation.w = std::cos(1.536 / 2.0);
      tf_->sendTransform({map_odom, odom_body});
      uamc_interfaces::msg::RouteProgress route;
      route.header.stamp = now;
      route.header.frame_id = "map";
      route.course_revision = "r2";
      route.route_id = "route";
      route.route_s_m = 0.70;
      route.status = route.LOCALISED;
      route.edge_id = "1286";
      route_->publish(route);
      uamc_interfaces::msg::SignalObservation signal;
      signal.header.stamp = now;
      signal.meta.valid = true;
      uamc_interfaces::msg::SignalState light;
      light.signal_id = "tl_junction";
      light.movement_id = "tl_junction_to_56";
      light.state = light.GREEN;
      light.confidence = 1.0;
      signal.signals.push_back(light);
      signals_->publish(signal);
      uamc_interfaces::msg::ZoneObservation zones;
      zones.header.stamp = now;
      zones.meta.valid = true;
      uamc_interfaces::msg::ZoneState exit;
      exit.zone_id = "z_junction_north_exit";
      exit.occupancy = exit.CLEAR;
      exit.coverage = exit.confidence = 1.0;
      zones.zones.push_back(exit);
      zones_->publish(zones);
    }
    Lane lane;
    lane.path.header.stamp = now;
    lane.path.header.frame_id = "base_link";
    lane.path.poses.resize(2);
    lane.path.poses[1].pose.position.x = 0.6;
    lane.path.poses[1].pose.orientation.w = 1.0;
    lane.valid = true;
    lane_->publish(lane);

    Motion motion;
    motion.header.stamp = now;
    motion.header.frame_id = "base_link";
    motion.backend_session_id = "mission_run_backend";
    motion.valid = true;
    motion.speed_mps = speed_;
    motion_->publish(motion);

    Assessment assessment;
    assessment.header.stamp = now;
    assessment.header.frame_id = "base_link";
    assessment.identity.session_id = "mission_run_session";
    assessment.identity.arm_id = "mission-run-arm";
    assessment.identity.run_id = sim_->run_id();
    assessment.request_source.stamp = now;
    assessment.lane_source.stamp = now;
    assessment.steering_rad = 0.0;
    assessment.coverage = Assessment::OCCUPIED;
    assessment.horizon_m = 0.8;
    assessment.contact_travel_m = 0.20;
    assessment.nearest_separation_m = separation_;
    assessment_->publish(assessment);
  }

  GoalHandle::SharedPtr start_goal(const std::string & arm_id)
  {
    Drive::Goal goal;
    goal.session_id = "mission_run_session";
    goal.task = signal_task() ? "signal_junction" : "obstacle_stop";
    goal.arm_id = arm_id;
    auto options = rclcpp_action::Client<Drive>::SendGoalOptions();
    options.feedback_callback = [this](GoalHandle::SharedPtr handle,
      std::shared_ptr<const Drive::Feedback> feedback) {
      if (feedback->phase == "stopping") {
        std::lock_guard<std::mutex> lock(mutex_);
        stopping_goal_id_ = handle->get_goal_id();
      }
    };
    options.result_callback = [this](const GoalHandle::WrappedResult & result) {
        std::lock_guard<std::mutex> lock(mutex_);
        wrapped_results_.push_back(result);
      };
    auto future = action_->async_send_goal(goal, options);
    if (future.wait_for(2s) != std::future_status::ready) {
      ADD_FAILURE() << "Goal response timed out";
      return nullptr;
    }
    return future.get();
  }

  // The client requests the result with the goal; wait for the recorded
  // callback of one started goal.
  GoalHandle::WrappedResult run_result(GoalHandle::SharedPtr goal_handle)
  {
    const auto end = Clock::now() + 2s;
    while (Clock::now() < end) {
      {
        std::lock_guard<std::mutex> lock(mutex_);
        for (const auto & result : wrapped_results_) {
          if (result.goal_id == goal_handle->get_goal_id()) {
            return result;
          }
        }
      }
      publish_inputs();
      std::this_thread::sleep_for(10ms);
    }
    ADD_FAILURE() << "Action result timed out";
    return GoalHandle::WrappedResult{};
  }

  bool cancel_accepted(GoalHandle::SharedPtr goal_handle)
  {
    try {
      auto future = action_->async_cancel_goal(goal_handle);
      if (future.wait_for(2s) != std::future_status::ready) {
        ADD_FAILURE() << "Cancel response timed out";
        return false;
      }
      return future.get()->return_code == action_msgs::srv::CancelGoal::Response::ERROR_NONE;
    } catch (const rclcpp_action::exceptions::UnknownGoalHandleError &) {
      // The goal already reached a terminal state; there is nothing left to
      // cancel.
      return false;
    }
  }

  bool stopping(const GoalHandle & handle)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    return stopping_goal_id_ == handle.get_goal_id();
  }

  MissionStatus sole_result(const std::string & run_id)
  {
    // The action result and the terminal topic travel independently.
    EXPECT_TRUE(pump_until([&]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return std::any_of(recorded_results_.begin(), recorded_results_.end(),
        [&](const MissionStatus & message) {return message.identity.run_id == run_id;});
    })) << "Run " << run_id << " did not publish a result";
    std::lock_guard<std::mutex> lock(mutex_);
    MissionStatus chosen{};
    int matches = 0;
    for (const auto & message : recorded_results_) {
      if (message.identity.run_id == run_id) {
        ++matches;
        chosen = message;
      }
    }
    EXPECT_EQ(matches, 1) << "Run " << run_id << " published " << matches << " results";
    return chosen;
  }

  void expect_no_more_results(std::size_t expected, Clock::duration duration = 120ms)
  {
    EXPECT_FALSE(pump_until([&]() {
      std::lock_guard<std::mutex> lock(mutex_);
      return recorded_results_.size() != expected || wrapped_results_.size() != expected;
    }, duration)) << "Expected " << expected << " results on each terminal channel";
  }

  rclcpp::Context::SharedPtr context_;
  rclcpp::Node::SharedPtr mission_;
  rclcpp::Node::SharedPtr sim_node_;
  std::unique_ptr<AuthoritySim> sim_;
  rclcpp_action::Client<Drive>::SharedPtr action_;
  rclcpp::Publisher<Lane>::SharedPtr lane_;
  rclcpp::Publisher<uamc_interfaces::msg::RouteProgress>::SharedPtr route_;
  rclcpp::Publisher<uamc_interfaces::msg::SignalObservation>::SharedPtr signals_;
  rclcpp::Publisher<uamc_interfaces::msg::ZoneObservation>::SharedPtr zones_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
  rclcpp::Subscription<uamc_interfaces::msg::DriveRequestV2>::SharedPtr request_sub_;
  std::vector<uamc_interfaces::msg::DriveRequestV2> requests_;
  rclcpp::Publisher<Assessment>::SharedPtr assessment_;
  rclcpp::Publisher<Motion>::SharedPtr motion_;
  rclcpp::Subscription<MissionStatus>::SharedPtr result_sub_;
  rclcpp::Subscription<MissionStatus>::SharedPtr status_sub_;
  MissionStatus latest_status_;
  std::unique_ptr<rclcpp::executors::MultiThreadedExecutor> executor_;
  std::thread spin_;
  std::mutex mutex_;
  std::vector<MissionStatus> recorded_results_;
  std::vector<GoalHandle::WrappedResult> wrapped_results_;
  rclcpp_action::GoalUUID stopping_goal_id_{};
  double speed_{0.12};
  double separation_{0.05};
};

class SignalMissionRun : public PracticeMissionRun
{
protected:
  bool signal_task() const override {return true;}
};

TEST_F(SignalMissionRun, TheCrosswalkReleaseWindowIsTheSessionsParameter)
{
  EXPECT_DOUBLE_EQ(mission_->get_parameter("crosswalk_release_window_m").as_double(), 1.5);
  EXPECT_DOUBLE_EQ(mission_->get_parameter("route_margin_m").as_double(), 0.15);
}

// A route task's rules come only from the session: a launch that leaves one out stops the node.
void expect_no_route_mission_with(const std::string & name, std::optional<double> value)
{
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init;
  init.set_domain_id(test_domain_id(79));
  context->init(0, nullptr, init);
  auto overrides = mission_overrides(true);
  overrides.erase(std::remove_if(overrides.begin(), overrides.end(), [&name](const rclcpp::Parameter & p) {
        return p.get_name() == name;
      }), overrides.end());
  if (value) {
    overrides.emplace_back(name, *value);
  }
  auto options = rclcpp::NodeOptions().context(context).parameter_overrides(overrides);
  EXPECT_ANY_THROW(uamc::make_practice_mission(options));
  context->shutdown("test done");
}

TEST(PracticeMissionRouteRules, ARouteTaskWithoutItsReleaseWindowDoesNotStart)
{
  expect_no_route_mission_with("crosswalk_release_window_m", std::nullopt);
  expect_no_route_mission_with("crosswalk_full_stop", std::nullopt);
}

TEST(PracticeMissionRouteRules, ARouteTaskWithAZeroReleaseWindowDoesNotStart)
{
  expect_no_route_mission_with("crosswalk_release_window_m", 0.0);
}

TEST(PracticeMissionRouteRules, ARouteTaskWithoutItsRouteMarginDoesNotStart)
{
  expect_no_route_mission_with("route_margin_m", std::nullopt);
}

TEST(PracticeMissionRouteRules, ARouteTaskWithANegativeRouteMarginDoesNotStart)
{
  expect_no_route_mission_with("route_margin_m", -0.1);
}

TEST_F(SignalMissionRun, GreenClearPublishesACourseBoundDriveRequest)
{
  auto goal = start_goal("mission-run-arm");
  ASSERT_NE(goal, nullptr);
  const bool drove = pump_until([&]() {
    std::lock_guard<std::mutex> lock(mutex_);
    return std::any_of(requests_.begin(), requests_.end(), [](const auto & request) {
      return request.source == "course_reference" && request.command.drive.speed > 0.0;
    });
  });
  std::lock_guard<std::mutex> lock(mutex_);
  ASSERT_TRUE(drove) << "mission=" << latest_status_.phase << ": " << latest_status_.reason
                     << ", requests=" << requests_.size();
}

// The review's defect: the cancellation was accepted before the fault that
// authority already recorded. The action status must report the faulted
// result, not the cancellation that authority rejected as obsolete.
TEST_F(PracticeMissionRun, CancelBeforeFaultStillReportsTheFaultedResult)
{
  const auto goal_handle = start_goal("mission-run-arm");
  ASSERT_NE(goal_handle, nullptr);
  ASSERT_TRUE(pump_until([this]() {return !sim_->run_id().empty();}));
  const std::string run_id = sim_->run_id();

  sim_->set_cancel_reply(CancelReply::HoldFirst);
  ASSERT_TRUE(cancel_accepted(goal_handle));
  ASSERT_TRUE(pump_until([this]() {return sim_->cancel_requests() >= 1;}));

  // Authority faults the run itself (backend loss) and will reject the held
  // cancellation as an obsolete run.
  sim_->revoke(Drive::Result::FAULTED, "Simulator backend missing, stale or blocked");

  const auto wrapped = run_result(goal_handle);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::FAULTED);
  EXPECT_EQ(wrapped.result->reason, "Simulator backend missing, stale or blocked");
  EXPECT_EQ(wrapped.result->run_id, run_id);

  const auto result = sole_result(run_id);
  EXPECT_EQ(result.outcome, Drive::Result::FAULTED);
  EXPECT_EQ(result.phase, "faulted");

  sim_->answer_held_cancel(false);
  sim_->publish();
  expect_no_more_results(1);
}

// A fault recorded before any cancellation ends the run, and a late action
// cancellation is rejected because the goal already left.
TEST_F(PracticeMissionRun, FaultBeforeCancelKeepsFaultedResultAndRejectsLateCancel)
{
  const auto goal_handle = start_goal("mission-run-arm");
  ASSERT_NE(goal_handle, nullptr);
  ASSERT_TRUE(pump_until([this]() {return !sim_->run_id().empty();}));
  const std::string run_id = sim_->run_id();

  // Stop closer than the declared minimum: the policy asks authority to fault.
  ASSERT_TRUE(pump_until([&]() {return stopping(*goal_handle);}));
  speed_ = 0.0;
  ASSERT_TRUE(pump_until([this]() {return sim_->fault_requests() == 1;}));

  const auto wrapped = run_result(goal_handle);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::FAULTED);
  EXPECT_EQ(wrapped.result->reason,
    "Obstacle stop lacks a measured approach or is outside the declared stop range");
  EXPECT_EQ(wrapped.result->run_id, run_id);
  EXPECT_EQ(sim_->cancel_requests(), 0);
  const auto result = sole_result(run_id);
  EXPECT_EQ(result.outcome, Drive::Result::FAULTED);

  // The goal has ended; a cancellation now cannot match the stored handle.
  EXPECT_FALSE(cancel_accepted(goal_handle));
  sim_->publish();
  expect_no_more_results(1);
}

// A direct operator Stop ends the run without any action cancellation: the
// goal stays active, so the valid terminal transition is an abort.
TEST_F(PracticeMissionRun, DirectStopEndsActiveGoalByAbortWithCancelledResult)
{
  const auto goal_handle = start_goal("mission-run-arm");
  ASSERT_NE(goal_handle, nullptr);
  ASSERT_TRUE(pump_until([this]() {return !sim_->run_id().empty();}));
  const std::string run_id = sim_->run_id();
  EXPECT_EQ(sim_->cancel_requests(), 0);

  sim_->revoke(Drive::Result::CANCELLED, "Operator Stop");

  const auto wrapped = run_result(goal_handle);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::ABORTED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::CANCELLED);
  EXPECT_EQ(wrapped.result->reason, "Operator Stop");
  EXPECT_EQ(wrapped.result->run_id, run_id);
  const auto result = sole_result(run_id);
  EXPECT_EQ(result.outcome, Drive::Result::CANCELLED);
  EXPECT_EQ(result.phase, "cancelled");
  sim_->publish();
  expect_no_more_results(1);
}

TEST_F(PracticeMissionRun, AcceptedScopedCancelWaitsForRevocationThenCancels)
{
  const auto goal_handle = start_goal("mission-run-arm");
  ASSERT_NE(goal_handle, nullptr);
  const std::string run_id = sim_->run_id();
  ASSERT_TRUE(cancel_accepted(goal_handle));
  ASSERT_TRUE(pump_until([this]() {return sim_->cancel_requests() >= 1;}));

  // A reply is not confirmation; even after the reply deadline and a fresh
  // status retaining the same run, neither terminal channel may publish.
  sim_->publish();
  expect_no_more_results(0, 300ms);
  EXPECT_EQ(sim_->cancel_requests(), 1);
  EXPECT_EQ(sim_->fault_requests(), 0);

  sim_->revoke(Drive::Result::CANCELLED, "Action cancellation");
  const auto wrapped = run_result(goal_handle);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::CANCELED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::CANCELLED);
  EXPECT_EQ(wrapped.result->reason, "Action cancellation");
  EXPECT_EQ(wrapped.result->run_id, run_id);
  const auto result = sole_result(run_id);
  EXPECT_EQ(result.outcome, Drive::Result::CANCELLED);
  EXPECT_EQ(result.phase, "cancelled");
  sim_->publish();
  expect_no_more_results(1);
}

TEST_F(PracticeMissionRun, CancelingGoalSucceedsWhenAuthorityConfirmsCompletion)
{
  const auto goal_handle = start_goal("mission-run-arm");
  ASSERT_NE(goal_handle, nullptr);
  const std::string run_id = sim_->run_id();
  ASSERT_TRUE(cancel_accepted(goal_handle));
  sim_->revoke(Drive::Result::COMPLETED, "Authority completed first");

  const auto wrapped = run_result(goal_handle);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::COMPLETED);
  EXPECT_EQ(wrapped.result->run_id, run_id);
  EXPECT_EQ(sole_result(run_id).outcome, Drive::Result::COMPLETED);
  expect_no_more_results(1);
}

TEST_F(PracticeMissionRun, LateCancelReplyDoesNotAffectNextRunCompletion)
{
  const auto first = start_goal("mission-run-arm");
  ASSERT_NE(first, nullptr);
  ASSERT_TRUE(pump_until([this]() {return !sim_->run_id().empty();}));
  const std::string first_run = sim_->run_id();
  sim_->set_cancel_reply(CancelReply::HoldFirst);
  ASSERT_TRUE(cancel_accepted(first));
  // The unanswered request must time out and allow one retry; keep the
  // original reply held until a different run is active.
  ASSERT_TRUE(pump_until([this]() {return sim_->cancel_requests() >= 2;}));
  sim_->revoke(Drive::Result::CANCELLED, "Action cancellation");
  EXPECT_EQ(run_result(first).code, rclcpp_action::ResultCode::CANCELED);
  EXPECT_EQ(sole_result(first_run).outcome, Drive::Result::CANCELLED);
  EXPECT_EQ(sim_->cancel_requests(), 2);

  const auto second = start_goal("mission-run-arm");
  ASSERT_NE(second, nullptr);
  ASSERT_TRUE(pump_until([this, first_run]() {return !sim_->run_id().empty() &&
    sim_->run_id() != first_run;}));
  const std::string second_run = sim_->run_id();

  // Measured moving approach into the stop band, then standstill dwell:
  // the qualification policy finishes and authority confirms the run.
  separation_ = 0.18;
  ASSERT_TRUE(pump_until([&]() {return stopping(*second);}));
  sim_->answer_held_cancel(true);
  expect_no_more_results(1);
  speed_ = 0.0;

  const auto wrapped = run_result(second);
  EXPECT_EQ(wrapped.code, rclcpp_action::ResultCode::SUCCEEDED);
  ASSERT_NE(wrapped.result, nullptr);
  EXPECT_EQ(wrapped.result->outcome, Drive::Result::COMPLETED);
  EXPECT_EQ(wrapped.result->run_id, second_run);
  const auto result = sole_result(second_run);
  EXPECT_EQ(result.outcome, Drive::Result::COMPLETED);
  EXPECT_EQ(result.phase, "completed");
  EXPECT_EQ(sim_->complete_requests(), 1);
  EXPECT_EQ(sim_->fault_requests(), 0);
  sim_->publish();
  expect_no_more_results(2);
}
}  // namespace
