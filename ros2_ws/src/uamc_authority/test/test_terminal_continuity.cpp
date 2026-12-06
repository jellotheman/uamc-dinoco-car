#include <chrono>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>

#include "gtest/gtest.h"
#include "motion_authority.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/change_authority.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"

namespace
{
using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;
using Control = uamc_interfaces::srv::ChangeAuthority;
using Status = uamc_interfaces::msg::AuthorityStatusV2;
using Backend = uamc_interfaces::msg::BackendStatus;
using BasicState = uamc_interfaces::msg::BasicStateV2;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Scan = sensor_msgs::msg::LaserScan;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using Outcome = uamc_interfaces::action::DrivePractice::Result;

class TerminalContinuity : public testing::Test
{
protected:
  enum class Delivery {InOrder, AssessmentBeforeRequest, AssessmentBeforeBoth};
  struct Renewal
  {
    Request request;
    Scan scan;
  };

  virtual double standstill_dwell() const {return 0.20;}
  virtual bool use_sim_clock() const {return false;}
  virtual bool basic_task() const {return false;}
  virtual bool activate_run() const {return true;}

  void SetUp() override
  {
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init;
    init.set_domain_id(76);
    context_->init(0, nullptr, init);
    auto options = rclcpp::NodeOptions().context(context_);
    node_ = std::make_shared<rclcpp::Node>("terminal_continuity_fixture", options);
    options.parameter_overrides({
      {"session_id", "test_session"}, {"standstill_dwell_s", standstill_dwell()},
      {"sensor_timeout_s", 0.15}, {"use_sim_time", use_sim_clock()},
      {"task", basic_task() ? "basic_heat" : "obstacle_stop"}
    });
    options.use_clock_thread(false);
    authority_ = uamc::make_motion_authority(options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    executor_->add_node(authority_);

    if (use_sim_clock()) {
      clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    }
    lane_ = node_->create_publisher<Lane>("/perception/lane", 5);
    scan_ = node_->create_publisher<Scan>("/scan", rclcpp::SensorDataQoS());
    backend_ = node_->create_publisher<Backend>("/sim/backend", 5);
    motion_ = node_->create_publisher<Motion>("/feedback/motion", 5);
    recorder_ = node_->create_publisher<Recorder>("/session/recorder", 5);
    intent_ = node_->create_publisher<Intent>("/mission/intent", 5);
    request_ = node_->create_publisher<Request>("/drive/request", 5);
    assessment_ = node_->create_publisher<Assessment>("/perception/stopping", 10);
    if (basic_task()) {
      course_ = node_->create_publisher<CourseFeatures>("/perception/course_features", 5);
      basic_ = node_->create_publisher<BasicState>("/mission/basic_state", 10);
    }
    status_sub_ = node_->create_subscription<Status>("/authority/status", 10,
      [this](const Status & message) {status_ = message;});


    const auto deadline = Clock::now() + 2s;
    while (!status_.ready && Clock::now() < deadline) {
      refresh();
      pump_for(15ms);
    }
    ASSERT_TRUE(status_.ready) << status_.reason;
    const auto arm = call(Control::Request::ARM, status_.revision);
    ASSERT_TRUE(arm.accepted) << arm.reason;
    arm_ = arm.arm_id;
    const auto registration = call(Control::Request::REGISTER);
    ASSERT_TRUE(registration.accepted) << registration.reason;
    if (activate_run()) {
      hold_for(55ms);
      ASSERT_EQ(status_.identity.run_id, "test_run");
      ASSERT_EQ(status_.reason, "Mission hold");
    }
  }

  void pump_for(Clock::duration duration)
  {
    const auto end = Clock::now() + duration;
    do {
      executor_->spin_some();
      std::this_thread::sleep_for(1ms);
    } while (Clock::now() < end);
  }

  void feedback(double speed, rclcpp::Duration age = rclcpp::Duration(0, 0), bool valid = true)
  {
    Motion motion;
    motion.header.stamp = node_->now() - age;
    motion.header.frame_id = "base_link";
    motion.backend_session_id = "test_backend";
    motion.valid = valid;
    motion.speed_mps = speed;
    motion_->publish(motion);
    executor_->spin_some();
  }

  Renewal refresh(
    uint8_t coverage = Assessment::OCCUPIED, bool hold = true,
    Delivery delivery = Delivery::InOrder, bool publish_command = true)
  {
    const auto now = node_->now();
    if (clock_) {
      rosgraph_msgs::msg::Clock clock;
      clock.clock = now;
      clock_->publish(clock);
      executor_->spin_some();
    }
    last_readiness_stamp_ = now;
    if (course_) {
      CourseFeatures camera;
      camera.header.stamp = now;
      camera.header.frame_id = "base_link";
      camera.valid = true;
      camera.finish_observed = finish_observed_;
      camera.finish_distance_m = 0.54;
      course_->publish(camera);
    }
    Lane lane;
    lane.path.header.stamp = now;
    lane.path.header.frame_id = "base_link";
    lane.valid = true;
    lane_->publish(lane);
    Scan scan;
    scan.header.stamp = now;
    scan.ranges = {1.0};
    if (delivery != Delivery::AssessmentBeforeBoth) {
      scan_->publish(scan);
    }
    backend_status(true);
    recorder_status(true);
    executor_->spin_some();

    Assessment assessment;
    assessment.header.stamp = now;
    assessment.header.frame_id = "base_link";
    assessment.identity.session_id = "test_session";
    assessment.coverage = Assessment::OCCUPIED;
    assessment.contact_travel_m = 0.20;
    assessment.nearest_separation_m = 0.20;
    assessment.horizon_m = 0.8;
    assessment_->publish(assessment);
    if (arm_.empty()) {
      feedback(0.0);
      return Renewal();
    }

    Intent intent;
    intent.header.stamp = now;
    intent.identity.session_id = "test_session";
    intent.identity.arm_id = arm_;
    intent.identity.run_id = "test_run";
    intent.hold = hold;
    if (basic_) {
      intent.speed_cap_mps = hold ? 0.0 : 0.12;
      publish_basic_state(intent);
    }
    intent_->publish(intent);
    if (!publish_command) {
      executor_->spin_some();
      return Renewal();
    }
    Request request;
    request.command.header = assessment.header;
    request.command.drive.speed = intent.speed_cap_mps;
    request.identity.session_id = intent.identity.session_id;
    request.identity.arm_id = intent.identity.arm_id;
    request.identity.run_id = intent.identity.run_id;
    request.lane_source.stamp = now;
    request.source = "lane_tracker";
    if (delivery == Delivery::InOrder) {
      request_->publish(request);
      executor_->spin_some();
    }

    assessment.identity.arm_id = intent.identity.arm_id;
    assessment.identity.run_id = intent.identity.run_id;
    assessment.request_source.stamp = now;
    assessment.lane_source.stamp = now;
    assessment.coverage = coverage;
    assessment_->publish(assessment);
    executor_->spin_some();
    return {request, scan};
  }

  void publish_basic_state(const Intent & intent)
  {
    BasicState state;
    state.header = intent.header;
    state.header.frame_id = "base_link";
    state.identity.session_id = intent.identity.session_id;
    state.identity.arm_id = intent.identity.arm_id;
    state.identity.run_id = intent.identity.run_id;
    state.phase = basic_phase_;
    state.hold = intent.hold;
    if (last_basic_phase_ != basic_phase_ || last_basic_hold_ != state.hold) {
      basic_epoch_ = intent.header.stamp;
      last_basic_phase_ = basic_phase_;
      last_basic_hold_ = state.hold;
    }
    state.reference_since = basic_epoch_;
    if (!freeze_basic_camera_) {basic_camera_stamp_ = intent.header.stamp;}
    if (!freeze_basic_scan_) {basic_scan_stamp_ = intent.header.stamp;}
    state.camera_source.stamp = basic_camera_stamp_;
    state.scan_source.stamp = basic_scan_stamp_;
    basic_->publish(state);
  }

  void deliver_sources(const Renewal & renewal, Delivery delivery)
  {
    if (delivery == Delivery::AssessmentBeforeBoth) {
      scan_->publish(renewal.scan);
    }
    request_->publish(renewal.request);
    executor_->spin_some();
  }

  void backend_status(bool ready, const std::string & backend_id = "test_backend")
  {
    Backend backend;
    backend.header.stamp = last_readiness_stamp_;
    backend.backend_session_id = backend_id;
    backend.ready = ready;
    backend_->publish(backend);
  }

  void recorder_status(bool ready, const std::string & path = "test_recording")
  {
    Recorder recorder;
    recorder.header.stamp = last_readiness_stamp_;
    recorder.path = path;
    recorder.ready = ready;
    recorder_->publish(recorder);
  }

  void hold_for(Clock::duration duration)
  {
    const auto end = Clock::now() + duration;
    do {
      refresh();
      feedback(0.0);
      pump_for(8ms);
    } while (Clock::now() < end);
  }

  void wait_for_next_status()
  {
    const auto previous = status_.header.stamp;
    for (auto end = Clock::now() + 100ms; status_.header.stamp == previous && Clock::now() < end;) {
      pump_for(1ms);
    }
    ASSERT_NE(status_.header.stamp, previous);
  }

  template<typename Service>
  Control::Response invoke(const std::string & endpoint, typename Service::Request::SharedPtr request)
  {
    auto client = node_->create_client<Service>(endpoint);
    auto future = client->async_send_request(request);
    if (executor_->spin_until_future_complete(future, 500ms) != rclcpp::FutureReturnCode::SUCCESS) {
      ADD_FAILURE() << "Timed out waiting for " << endpoint;
      return Control::Response();
    }
    const auto result = future.get()->reply;
    Control::Response reply;
    reply.accepted = result.accepted; reply.reason = result.reason;
    reply.session_id = result.session_id; reply.revision = result.revision; reply.arm_id = result.arm_id;
    return reply;
  }
  Control::Response call(uint8_t operation, uint64_t revision = 0)
  {
    if (operation == Control::Request::ARM) {
      auto r = std::make_shared<uamc_interfaces::srv::ArmAuthority::Request>();
      r->session_id = "test_session"; r->expected_revision = revision;
      return invoke<uamc_interfaces::srv::ArmAuthority>("/authority/arm", r);
    }
    if (operation == Control::Request::STOP) {
      auto r = std::make_shared<uamc_interfaces::srv::StopAuthority::Request>();
      r->session_id = "test_session";
      return invoke<uamc_interfaces::srv::StopAuthority>("/authority/stop", r);
    }
    if (operation == Control::Request::REGISTER) {
      auto r = std::make_shared<uamc_interfaces::srv::RegisterRun::Request>();
      r->identity.session_id = "test_session"; r->identity.arm_id = arm_; r->identity.run_id = "test_run";
      return invoke<uamc_interfaces::srv::RegisterRun>("/authority/register_run", r);
    }
    auto r = std::make_shared<uamc_interfaces::srv::CompleteRun::Request>();
    r->identity.session_id = "test_session"; r->identity.arm_id = arm_; r->identity.run_id = "test_run";
    r->expected_revision = revision; r->reason = "Fixture terminal completion";
    return invoke<uamc_interfaces::srv::CompleteRun>("/authority/complete_run", r);
  }

  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr authority_;
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<Lane>::SharedPtr lane_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Backend>::SharedPtr backend_;
  rclcpp::Publisher<Motion>::SharedPtr motion_;
  rclcpp::Publisher<Recorder>::SharedPtr recorder_;
  rclcpp::Publisher<Intent>::SharedPtr intent_;
  rclcpp::Publisher<Request>::SharedPtr request_;
  rclcpp::Publisher<Assessment>::SharedPtr assessment_;
  rclcpp::Publisher<BasicState>::SharedPtr basic_;
  rclcpp::Publisher<CourseFeatures>::SharedPtr course_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  Status status_;
  builtin_interfaces::msg::Time last_readiness_stamp_;
  builtin_interfaces::msg::Time basic_epoch_;
  builtin_interfaces::msg::Time basic_camera_stamp_;
  builtin_interfaces::msg::Time basic_scan_stamp_;
  bool freeze_basic_camera_{};
  bool freeze_basic_scan_{};
  std::uint8_t basic_phase_{BasicState::STOP_INTERSECTION};
  std::uint8_t last_basic_phase_{BasicState::FAULT};
  bool last_basic_hold_{};
  bool finish_observed_{};
  std::string arm_;
};

class BasicTerminalContinuity : public TerminalContinuity
{
protected:
  bool basic_task() const override {return true;}
};

TEST_F(BasicTerminalContinuity, BypassJoinsAdvancingEvidencePastDepartureFreshness)
{
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  const auto departure_epoch = basic_epoch_;
  const auto end = Clock::now() + 400ms;
  bool permitted_after_expiry = false;
  while (Clock::now() < end) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
    if (Clock::now() + 200ms >= end && status_.permitted) {permitted_after_expiry = true;}
  }
  EXPECT_EQ(basic_epoch_, departure_epoch);
  EXPECT_TRUE(permitted_after_expiry) << status_.reason;
  EXPECT_TRUE(status_.armed) << status_.revoked_reason;
}

TEST_F(BasicTerminalContinuity, BypassRejectsExpiredCameraReference)
{
  const std::string expected_reason =
    "Waiting for matching current Basic state, intent and observations";
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;
  freeze_basic_camera_ = true;
  bool saw_wait_reason = false;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
    if (!status_.permitted && status_.reason == expected_reason) {
      saw_wait_reason = true;
    }
  }
  EXPECT_TRUE(saw_wait_reason) << status_.reason;
  EXPECT_FALSE(status_.permitted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, expected_reason);
  EXPECT_EQ(status_.reason, expected_reason);
}

TEST_F(BasicTerminalContinuity, BypassRejectsExpiredScanReference)
{
  const std::string expected_reason =
    "Waiting for matching current Basic state, intent and observations";
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;
  freeze_basic_scan_ = true;
  bool saw_wait_reason = false;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
    if (!status_.permitted && status_.reason == expected_reason) {
      saw_wait_reason = true;
    }
  }
  EXPECT_TRUE(saw_wait_reason) << status_.reason;
  EXPECT_FALSE(status_.permitted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, expected_reason);
  EXPECT_EQ(status_.reason, expected_reason);
}

TEST_F(BasicTerminalContinuity, ACurrentOldRequestCannotDriveAfterAReferenceTransition)
{
  basic_phase_ = BasicState::APPROACH_CROSSWALK;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;

  basic_phase_ = BasicState::APPROACH_OBSTRUCTION;
  refresh(Assessment::CLEAR, false, Delivery::InOrder, false);
  wait_for_next_status();
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.reason, "Waiting for a request within the active Basic reference");
  EXPECT_TRUE(status_.armed);

  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  EXPECT_TRUE(status_.permitted) << status_.reason;
}

TEST_F(BasicTerminalContinuity, FinishRequiresIndependentMarkerAndFreshMeasuredDwell)
{
  // The normal fixture maintains an obstacle inside the Qualification band
  // throughout the hold. That cannot complete a Basic task.
  basic_phase_ = BasicState::STOP_AT_FINISH;
  hold_for(280ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);

  finish_observed_ = true;
  hold_for(70ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  hold_for(240ms);
  const auto delayed_revision = status_.revision;

  finish_observed_ = false;
  refresh();
  finish_observed_ = true;
  refresh();
  EXPECT_FALSE(call(Control::Request::COMPLETE, delayed_revision).accepted);
  ASSERT_TRUE(status_.armed) << status_.revoked_reason;

  hold_for(280ms);
  const auto result = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(result.accepted) << result.reason;
  pump_for(5ms);
  EXPECT_EQ(status_.revoked_outcome, Outcome::COMPLETED);
}

TEST_F(TerminalContinuity, MotionInterruptsCompletionAndDelayCannotReuseRebuiltDwell)
{
  hold_for(280ms);
  const auto delayed_revision = status_.revision;
  feedback(0.12);
  feedback(0.0);
  const auto interrupted = call(Control::Request::COMPLETE, delayed_revision);
  ASSERT_FALSE(interrupted.accepted);
  EXPECT_FALSE(call(Control::Request::COMPLETE, interrupted.revision).accepted);
  ASSERT_TRUE(status_.armed);
  hold_for(280ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, delayed_revision).accepted);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
  pump_for(5ms);
  EXPECT_EQ(status_.revoked_outcome, Outcome::COMPLETED);
}

TEST_F(TerminalContinuity, LostAndRestoredObstacleBreaksDwellBetweenAuthorityTicks)
{
  hold_for(280ms);
  const auto delayed_revision = status_.revision;
  wait_for_next_status();
  const auto last_tick = status_.header.stamp;
  refresh(Assessment::CLEAR);
  refresh();
  feedback(0.0);
  ASSERT_EQ(status_.header.stamp, last_tick);
  EXPECT_FALSE(call(Control::Request::COMPLETE, delayed_revision).accepted);
  ASSERT_TRUE(status_.armed);
  hold_for(280ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, delayed_revision).accepted);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

TEST_F(TerminalContinuity, LostAndRestoredHoldBreaksDwellBetweenAuthorityTicks)
{
  hold_for(280ms);
  wait_for_next_status();
  const auto last_tick = status_.header.stamp;
  refresh(Assessment::OCCUPIED, false);
  refresh();
  feedback(0.0);
  ASSERT_EQ(status_.header.stamp, last_tick);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  ASSERT_TRUE(status_.armed);
  hold_for(280ms);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

TEST_F(TerminalContinuity, StaleAndInvalidMotionDiscardPreviousDwell)
{
  hold_for(280ms);
  feedback(0.0, rclcpp::Duration(1, 0));
  feedback(0.0);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  ASSERT_TRUE(status_.armed);
  hold_for(280ms);
  wait_for_next_status();
  const auto last_tick = status_.header.stamp;
  feedback(0.0, rclcpp::Duration(0, 0), false);
  feedback(0.0);
  ASSERT_EQ(status_.header.stamp, last_tick);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  ASSERT_TRUE(status_.armed) << status_.revoked_reason;
  hold_for(280ms);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

TEST_F(TerminalContinuity, MotionSourceGapDiscardsDwellEvenWithFreshEndpoints)
{
  hold_for(280ms);
  const auto motion_sent = Clock::now();
  feedback(0.0);
  while (Clock::now() - motion_sent < 137ms) {
    refresh();
    pump_for(1ms);
  }
  feedback(0.0, rclcpp::Duration(-1, 980000000));  // 20 ms of tolerated clock skew.
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  ASSERT_TRUE(status_.armed);
  hold_for(280ms);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

TEST_F(TerminalContinuity, OperatorStopNeedsNeitherDwellNorCurrentCompletionRevision)
{
  const auto stop = call(Control::Request::STOP, 0);
  EXPECT_TRUE(stop.accepted) << stop.reason;
  pump_for(5ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_outcome, Outcome::CANCELLED);
}

class ReorderedFinish : public TerminalContinuity
{
protected:
  double standstill_dwell() const override {return 0.45;}
};

TEST_F(ReorderedFinish, HealthyAssessmentFirstRenewalsQualifyAndAwaitMatchingSources)
{
  for (const auto end = Clock::now() + 570ms; Clock::now() < end;) {
    const auto renewal = refresh(Assessment::OCCUPIED, true, Delivery::AssessmentBeforeBoth);
    feedback(0.0);
    pump_for(6ms);
    deliver_sources(renewal, Delivery::AssessmentBeforeBoth);
    feedback(0.0);
  }
  wait_for_next_status();
  ASSERT_EQ(status_.reason, "Mission hold");
  const auto qualifying_revision = status_.revision;
  const auto renewal = refresh(Assessment::OCCUPIED, true, Delivery::AssessmentBeforeBoth);
  pump_for(31ms);
  ASSERT_TRUE(status_.armed);
  EXPECT_NE(status_.reason, "Mission hold");
  const auto awaiting = call(Control::Request::COMPLETE, qualifying_revision);
  EXPECT_FALSE(awaiting.accepted);
  EXPECT_EQ(awaiting.revision, qualifying_revision);
  request_->publish(renewal.request);
  executor_->spin_some();
  const auto awaiting_scan = call(Control::Request::COMPLETE, qualifying_revision);
  EXPECT_FALSE(awaiting_scan.accepted);
  EXPECT_EQ(awaiting_scan.revision, qualifying_revision);
  scan_->publish(renewal.scan);
  executor_->spin_some();
  const auto completion = call(Control::Request::COMPLETE, qualifying_revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

TEST_F(ReorderedFinish, UnmatchedRenewalCannotOutlivePreviouslyProvenPair)
{
  hold_for(530ms);
  const auto old_revision = status_.revision;
  Renewal renewal;
  const auto pending = Delivery::AssessmentBeforeRequest;
  for (const auto end = Clock::now() + 165ms; Clock::now() < end;) {
    renewal = refresh(Assessment::OCCUPIED, true, pending);
    feedback(0.0);
    pump_for(5ms);
  }
  ASSERT_TRUE(status_.armed) << status_.revoked_reason;
  const auto awaiting = call(Control::Request::COMPLETE, old_revision);
  EXPECT_FALSE(awaiting.accepted);
  EXPECT_NE(awaiting.revision, old_revision);
  deliver_sources(renewal, pending);
  feedback(0.0);
  EXPECT_FALSE(call(Control::Request::COMPLETE, awaiting.revision).accepted);
  ASSERT_TRUE(status_.armed) << status_.revoked_reason;
  hold_for(540ms);
  const auto completion = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
}

class PausedClockFinish : public TerminalContinuity
{
protected:
  bool use_sim_clock() const override {return true;}
};

TEST_F(PausedClockFinish, SameStampBackendLossInvalidatesDwellDespiteDuplicatePositive)
{
  const auto active_revision = status_.revision;
  hold_for(310ms);
  const auto old_revision = status_.revision;
  ASSERT_GT(old_revision, active_revision);
  const auto paused_stamp = authority_->now().nanoseconds();
  backend_status(false);
  executor_->spin_some();
  backend_status(true, "other_backend");
  backend_status(true);
  executor_->spin_some();
  EXPECT_EQ(authority_->now().nanoseconds(), paused_stamp);
  const auto rejected = call(Control::Request::COMPLETE, old_revision);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_NE(rejected.revision, old_revision);
  pump_for(35ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_EQ(status_.revoked_reason, "Simulator backend missing, stale or blocked");
  refresh();
  pump_for(30ms);
  EXPECT_TRUE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_TRUE(call(Control::Request::STOP).accepted);
}

TEST_F(PausedClockFinish, SameStampRecorderLossInvalidatesDwellDespiteDuplicatePositive)
{
  const auto active_revision = status_.revision;
  hold_for(310ms);
  const auto old_revision = status_.revision;
  ASSERT_GT(old_revision, active_revision);
  const auto paused_stamp = authority_->now().nanoseconds();
  recorder_status(false);
  executor_->spin_some();
  recorder_status(true, "other_recording");
  recorder_status(true);
  executor_->spin_some();
  EXPECT_EQ(authority_->now().nanoseconds(), paused_stamp);
  const auto rejected = call(Control::Request::COMPLETE, old_revision);
  EXPECT_FALSE(rejected.accepted);
  EXPECT_NE(rejected.revision, old_revision);
  pump_for(35ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_EQ(status_.revoked_reason, "Recorder missing, stale or blocked");
  refresh();
  pump_for(30ms);
  EXPECT_TRUE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_TRUE(call(Control::Request::STOP).accepted);
}
}  // namespace

class ReservedRun : public TerminalContinuity
{
protected:
  bool activate_run() const override {return false;}
};

TEST_F(ReservedRun, StaleAndEmptyCancellationCannotRevokeReservation)
{
  using Cancel = uamc_interfaces::srv::CancelRun;
  auto request = std::make_shared<Cancel::Request>();
  request->identity.session_id = "test_session";
  request->identity.arm_id = arm_;
  request->identity.run_id = "obsolete_run";
  EXPECT_FALSE(invoke<Cancel>("/authority/cancel_run", request).accepted);
  request->identity.run_id.clear();
  EXPECT_FALSE(invoke<Cancel>("/authority/cancel_run", request).accepted);
  request->identity.run_id = "test_run";
  EXPECT_TRUE(invoke<Cancel>("/authority/cancel_run", request).accepted);
  EXPECT_FALSE(invoke<Cancel>("/authority/cancel_run", request).accepted);
}

TEST(TypedAuthorityService, StopIsAvailableForCurrentDisarmedSession)
{
  auto context = std::make_shared<rclcpp::Context>();
  rclcpp::InitOptions init;
  init.set_domain_id(77);
  context->init(0, nullptr, init);
  auto options = rclcpp::NodeOptions().context(context).parameter_overrides({{"session_id", "typed_session"}});
  auto authority = uamc::make_motion_authority(options);
  auto client_node = std::make_shared<rclcpp::Node>("typed_stop_fixture", options);
  auto client = client_node->create_client<uamc_interfaces::srv::StopAuthority>("/authority/stop");
  ASSERT_TRUE(client->wait_for_service(1s));
  rclcpp::ExecutorOptions executor_options;
  executor_options.context = context;
  rclcpp::executors::SingleThreadedExecutor executor(executor_options);
  executor.add_node(client_node);
  executor.add_node(authority);
  auto request = std::make_shared<uamc_interfaces::srv::StopAuthority::Request>();
  request->session_id = "typed_session";
  auto future = client->async_send_request(request);
  ASSERT_EQ(executor.spin_until_future_complete(future, 1s), rclcpp::FutureReturnCode::SUCCESS);
  EXPECT_TRUE(future.get()->reply.accepted);
  context->shutdown("finished");
}
