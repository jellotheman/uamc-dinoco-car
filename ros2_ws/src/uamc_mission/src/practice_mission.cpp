#include "uamc_mission/practice_mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <functional>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "basic_course.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_mission/body_reference.hpp"
#include "uamc_tracking/tracker.hpp"
#include "uamc_mission/qualification_policy.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_mission/terminal_driver.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using Drive = uamc_interfaces::action::DrivePractice;
using Authority = uamc_interfaces::msg::AuthorityStatusV2;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using Register = uamc_interfaces::srv::RegisterRun;
using Cancel = uamc_interfaces::srv::CancelRun;
using Complete = uamc_interfaces::srv::CompleteRun;
using Fault = uamc_interfaces::srv::FaultRun;
using Lane = uamc_interfaces::msg::LaneObservation;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Status = uamc_interfaces::msg::MissionStatusV2;
using GoalHandle = rclcpp_action::ServerGoalHandle<Drive>;

class PracticeMission : public rclcpp::Node
{
public:
  explicit PracticeMission(const rclcpp::NodeOptions & options) : Node("practice_mission", options)
  {
    state_.identity.session_id = declare_parameter("session_id", std::string{});
    state_.task = declare_parameter("task", std::string("obstacle_stop"));
    state_.phase = "idle";
    state_.reason = "Waiting for Arm and Start";
    tracking_config_.name = "lane";
    tracking_config_.wheelbase_m = declare_parameter("wheelbase", 0.232);
    tracking_config_.lookahead_m = declare_parameter("lookahead_m", 0.60);
    const auto tracker_class = declare_parameter("tracker", std::string("uamc_tracking/PurePursuitTracker"));
    const auto max_speed = declare_parameter("max_speed", 0.24);
    qualification_limits_.cruise_speed_mps = declare_parameter("cruise_speed_mps", 0.16);
    tracking_config_.max_steering_rad = declare_parameter("max_steering", 0.5);
    timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    tracking_config_.max_reference_age_s = timeout_;
    qualification_limits_.stop_target_m = declare_parameter("stop_target_m", 0.22);
    qualification_limits_.stop_near_m = declare_parameter("stop_near_m", 0.12);
    qualification_limits_.stop_far_m = declare_parameter("stop_far_m", 0.32);
    qualification_limits_.standstill_speed_mps = declare_parameter("standstill_speed_mps", 0.015);
    qualification_limits_.standstill_dwell_s = declare_parameter("standstill_dwell_s", 0.45);
    const double positive_limits[] = {
      tracking_config_.wheelbase_m, tracking_config_.lookahead_m, max_speed,
      qualification_limits_.cruise_speed_mps, tracking_config_.max_steering_rad, timeout_,
      qualification_limits_.stop_near_m, qualification_limits_.stop_target_m,
      qualification_limits_.stop_far_m, qualification_limits_.standstill_speed_mps,
      qualification_limits_.standstill_dwell_s
    };
    if (state_.identity.session_id.empty() ||
      !std::all_of(std::begin(positive_limits), std::end(positive_limits),
        [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      qualification_limits_.cruise_speed_mps > max_speed ||
      tracking_config_.max_steering_rad >= 1.4 ||
      qualification_limits_.stop_target_m <= qualification_limits_.stop_near_m ||
      qualification_limits_.stop_far_m <= qualification_limits_.stop_target_m)
    {
      throw std::invalid_argument("Invalid simulated mission profile or session");
    }

    tracker_ = load_tracker(tracker_class, tracking_config_);
    if (state_.task == "basic_heat") {
      basic_course_ = std::make_unique<BasicCourse>(
        *this, tracking_config_, tracker_, qualification_limits_, timeout_);
    } else if (state_.task != "obstacle_stop") {
      throw std::invalid_argument("Unknown practice task");
    }

    intents_ = create_publisher<Intent>("/mission/intent", 5);
    requests_ = create_publisher<Request>("/drive/request", 5);
    statuses_ = create_publisher<Status>("/mission/status", 10);
    results_ = create_publisher<Status>("/mission/result", rclcpp::QoS(10).transient_local());

    lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](Lane::ConstSharedPtr message) {
      lane_.update(message, message->path.header.stamp);
      if (basic_course_ && lane_.value == message) {
        basic_course_->observe_lane(message);
      }
    });
    assessment_sub_ = create_subscription<Assessment>("/perception/stopping", 10,
      [this](const Assessment & message) {
        if (basic_course_ && message.identity.session_id == state_.identity.session_id) {
          basic_course_->observe_straight(message);
        }
        if (goal_ && message.identity.session_id == state_.identity.session_id &&
          message.identity.arm_id == state_.identity.arm_id && message.identity.run_id == state_.identity.run_id)
        {
          assessment_.update(message, message.request_source.stamp);
        }
      });
    motion_sub_ = create_subscription<Motion>("/feedback/motion", 10,
      [this](const Motion & message) {observe_motion(message);});
    authority_sub_ = create_subscription<Authority>("/authority/status", 10,
      [this](const Authority & message) {
        if (message.identity.session_id == state_.identity.session_id &&
          (!authority_ || message.revision >= authority_->revision)) {
          authority_ = message;
        }
      });

    // The bounded registration wait is specific to Start. Its authority
    // reply must arrive before goal admission. The reply callback runs on
    // another executor thread, and the independent Stop remains available.
    control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    register_ = create_client<Register>("/authority/register_run", rclcpp::ServicesQoS(), control_group_);
    cancel_ = create_client<Cancel>("/authority/cancel_run", rclcpp::ServicesQoS(), control_group_);
    complete_ = create_client<Complete>("/authority/complete_run", rclcpp::ServicesQoS(), control_group_);
    fault_ = create_client<Fault>("/authority/fault_run", rclcpp::ServicesQoS(), control_group_);
    action_ = rclcpp_action::create_server<Drive>(
      this, "/mission/drive_practice",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Drive::Goal> goal) {
        return admit(uuid, *goal);
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        if (goal != goal_ || !terminal_driver_->can_request() || !cancel_->service_is_ready()) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        request_terminal(Terminal::Cancel, "Action cancellation");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        goal_ = goal;
        tick();
      });
    timer_ = create_wall_timer(30ms, [this]() {tick();});
  }

private:
  std::optional<std::uint64_t> reserve_start(const std::string & arm_id, const std::string & run_id)
  {
    if (!register_->service_is_ready()) {return std::nullopt;}
    auto request = std::make_shared<Register::Request>();
    request->identity.session_id = state_.identity.session_id;
    request->identity.arm_id = arm_id;
    request->identity.run_id = run_id;
    auto response = register_->async_send_request(request);
    if (response.wait_for(180ms) != std::future_status::ready) {
      register_->remove_pending_request(response);
      RCLCPP_WARN(get_logger(), "Start reservation reply timed out for run %s", run_id.c_str());
      return std::nullopt;
    }
    const auto reply = response.get()->reply;
    if (!reply.accepted || reply.session_id != state_.identity.session_id || reply.arm_id != arm_id) {
      return std::nullopt;
    }
    return reply.revision;
  }

  enum class Terminal {Cancel, Complete, Fault};

  struct PendingTerminalRequest
  {
    Terminal operation;
    std::int64_t request_id;
    SteadyClock::time_point deadline;
    // Erase the service-specific future; replies only govern retries.
    std::function<bool()> ready;
    std::function<bool(const std::string &)> accepted;
  };

  template<typename Service>
  void send_terminal(Terminal operation, rclcpp::Client<Service> & client,
    const std::shared_ptr<typename Service::Request> & request)
  {
    const auto deadline = SteadyClock::now() + 180ms;
    auto handle = client.async_send_request(request);
    const auto request_id = handle.request_id;
    auto future = handle.future.share();
    pending_ = PendingTerminalRequest{
      operation, request_id, deadline,
      [future]() {return future.wait_for(0ms) == std::future_status::ready;},
      [future](const std::string & session_id) {
        const auto & reply = future.get()->reply;
        return reply.accepted && reply.session_id == session_id;
      }};
  }

  void remove_pending_terminal()
  {
    if (!pending_) {return;}
    const auto request_id = pending_->request_id;
    switch (pending_->operation) {
      case Terminal::Cancel: cancel_->remove_pending_request(request_id); break;
      case Terminal::Complete: complete_->remove_pending_request(request_id); break;
      case Terminal::Fault: fault_->remove_pending_request(request_id); break;
    }
    pending_.reset();
  }

  void poll_pending_reply()
  {
    if (!pending_) {return;}
    if (pending_->ready()) {
      terminal_driver_->observe_reply(pending_->accepted(state_.identity.session_id));
      pending_.reset();
    } else if (SteadyClock::now() > pending_->deadline) {
      remove_pending_terminal();
      terminal_driver_->observe_reply(false);
    }
  }

  void request_terminal(Terminal operation, const std::string & reason)
  {
    if (operation == Terminal::Complete && (!authority_ ||
      authority_->identity.arm_id != state_.identity.arm_id ||
      authority_->identity.run_id != state_.identity.run_id)) {return;}
    const bool ready = operation == Terminal::Cancel ? cancel_->service_is_ready() :
      operation == Terminal::Complete ? complete_->service_is_ready() : fault_->service_is_ready();
    if (!ready || !terminal_driver_->begin_request()) {return;}
    switch (operation) {
      case Terminal::Cancel: {
        auto request = std::make_shared<Cancel::Request>();
        request->identity = state_.identity;
        send_terminal(operation, *cancel_, request);
        break;
      }
      case Terminal::Complete: {
        auto request = std::make_shared<Complete::Request>();
        request->identity = state_.identity;
        request->expected_revision = authority_->revision;
        request->reason = reason;
        send_terminal(operation, *complete_, request);
        break;
      }
      case Terminal::Fault: {
        auto request = std::make_shared<Fault::Request>();
        request->identity = state_.identity;
        request->reason = reason;
        send_terminal(operation, *fault_, request);
        break;
      }
    }
  }

  rclcpp_action::GoalResponse admit(const rclcpp_action::GoalUUID & uuid, const Drive::Goal & goal)
  {
    if (goal_ || goal.session_id != state_.identity.session_id || goal.task != state_.task ||
      goal.arm_id.empty())
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    const std::string run = rclcpp_action::to_string(uuid);
    const auto registration_revision = reserve_start(goal.arm_id, run);
    if (!registration_revision) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    state_.identity.run_id = run;
    state_.identity.arm_id = goal.arm_id;
    state_.phase = "driving";
    state_.reason = "Tracking camera lane";
    state_.outcome = 0;
    state_.progress_m = 0.0;
    assessment_ = Sample<Assessment>{};
    recent_motion_ = 0;
    last_speed_ = 0.0;
    if (basic_course_) {
      basic_course_->start();
    } else {
      qualification_.emplace(qualification_limits_);
    }
    previous_publish_ = 0;
    terminal_driver_.emplace(run, goal.arm_id, *registration_revision);
    return rclcpp_action::GoalResponse::ACCEPT_AND_EXECUTE;
  }

  void observe_motion(const Motion & message)
  {
    const auto current = stamp_ns(message.header.stamp);
    if (current <= stamp_ns(motion_.stamp) || !authority_ ||
      message.backend_session_id != authority_->backend_session_id)
    {
      return;
    }
    motion_.update(message, message.header.stamp);
    if (!goal_) {
      return;
    }
    if (!message.valid || !std::isfinite(message.speed_mps) || message.speed_mps < 0.0 ||
      message.header.frame_id != "base_link")
    {
      record_task_motion(std::nullopt, false);
      recent_motion_ = 0;
      return;
    }
    const double dt = (current - recent_motion_) * 1e-9;
    const bool continuous = recent_motion_ && dt <= timeout_;
    if (continuous) {
      state_.progress_m += 0.5 * (last_speed_ + message.speed_mps) * dt;
    }
    recent_motion_ = current;
    last_speed_ = message.speed_mps;
    record_task_motion(MeasuredMotion{current, message.speed_mps}, continuous);
  }

  void record_task_motion(std::optional<MeasuredMotion> motion, bool continuous)
  {
    if (basic_course_) {
      basic_course_->observe_motion(motion, continuous);
    } else {
      qualification_->observe_motion(motion, continuous);
    }
  }

  void tick()
  {
    if (goal_ && authority_ && terminal_driver_->confirm_revoked(
        authority_->revision, authority_->identity.arm_id, authority_->revoked_run_id))
    {
      finish_authoritative();
    }
    poll_pending_reply();
    const auto ros_now = now();
    state_.header.stamp = ros_now;
    statuses_->publish(state_);
    if (basic_course_ && !goal_) {
      basic_course_->publish_idle(ros_now, state_);
    }
    if (goal_ && goal_->is_canceling()) {
      // Stop renewal even if the scoped Stop cannot be delivered.
      request_terminal(Terminal::Cancel, "Action cancellation");
      return;
    }
    if (!goal_ || ros_now.nanoseconds() <= previous_publish_) {
      return;
    }
    previous_publish_ = ros_now.nanoseconds();
    drive(ros_now);
  }

  void drive(const rclcpp::Time & ros_now)
  {
    const auto now_ns = ros_now.nanoseconds();
    std::optional<double> desired;
    if (lane_.current(now_ns, timeout_)) {
      const auto & lane = **lane_.value;
      if (lane.valid && lane.path.header.frame_id == "base_link") {
        const auto tracked = tracker_->track(
          body_reference(lane.path.poses, stamp_ns(lane_.stamp),
            [](const auto & point) -> const auto & {return point.pose.position;}),
          qualification_limits_.cruise_speed_mps, body_state(now_ns));
        if (tracked.steering) {
          desired = tracked.steering->steering_rad;
        }
      }
    }
    if (basic_course_) {
      const auto command = basic_course_->step(ros_now, state_, lane_, desired, fresh_motion(now_ns));
      const auto & decision = command.decision;
      state_.phase = decision.activity;
      state_.reason = decision.reason;
      publish_command(ros_now, decision.task, command.steering_rad);
      if (decision.task.state == TaskState::Finish) {
        request_terminal(Terminal::Complete, decision.reason);
      } else if (decision.task.fault) {
        request_terminal(Terminal::Fault, decision.reason);
      }
      return;
    }
    if (!desired) {
      publish_intent(ros_now, true, 0.0);
      return;
    }
    std::optional<StopAssessment> assessment;
    if (assessment_.current(now_ns, timeout_) &&
      current_stamp(assessment_.value->header.stamp, now_ns, timeout_))
    {
      const auto & sample = *assessment_.value;
      assessment = StopAssessment{
        stamp_ns(sample.request_source.stamp), std::nullopt, sample.steering_rad};
      if (sample.coverage == Assessment::OCCUPIED && std::isfinite(sample.nearest_separation_m)) {
        assessment->occupied_separation_m = sample.nearest_separation_m;
      }
    }
    const auto decision = qualification_->step(now_ns, assessment, fresh_motion(now_ns));
    if (decision.began_hold) {
      state_.phase = "stopping";
      state_.reason = "Holding for measured standstill in front of obstacle";
    } else if (decision.state == TaskState::Travel && state_.phase == "stopping") {
      state_.phase = "driving";
      state_.reason = "Tracking camera lane";
    }

    publish_command(ros_now, decision, decision.hold_steering_rad.value_or(*desired));
    drive_terminal(decision);
  }

  std::optional<MeasuredMotion> fresh_motion(std::int64_t now_ns) const
  {
    if (!motion_.current(now_ns, timeout_) || !motion_.value->valid ||
      !std::isfinite(motion_.value->speed_mps) ||
      (basic_course_ && (motion_.value->header.frame_id != "base_link" ||
      motion_.value->speed_mps < 0.0)))
    {
      return std::nullopt;
    }
    return MeasuredMotion{stamp_ns(motion_.stamp), motion_.value->speed_mps};
  }

  void publish_command(const rclcpp::Time & ros_now, const TaskDecision & decision, double steering)
  {
    publish_intent(ros_now, decision.state != TaskState::Travel, decision.speed_mps);
    publish_request(ros_now, decision.speed_mps, steering);
    auto feedback = std::make_shared<Drive::Feedback>();
    feedback->phase = state_.phase;
    feedback->reason = state_.reason;
    feedback->progress_m = state_.progress_m;
    if (goal_->is_active()) {
      goal_->publish_feedback(feedback);
    }
  }

  void drive_terminal(const TaskDecision & decision)
  {
    if (decision.state == TaskState::Finish) {
      request_terminal(
        Terminal::Complete, "Obstacle confirmed within stop range at measured standstill");
    } else if (decision.fault) {
      switch (*decision.fault) {
        case TaskFault::ObstacleLost:
          request_terminal(Terminal::Fault, "In-path obstacle evidence lost while stopping");
          break;
        case TaskFault::StopCriteriaUnmet:
          request_terminal(
            Terminal::Fault,
            "Obstacle stop lacks a measured approach or is outside the declared stop range");
          break;
        case TaskFault::RequiredEvidenceLost:
          request_terminal(Terminal::Fault, "Required task observations or motion lost");
          break;
      }
    }
  }

  void publish_intent(const rclcpp::Time & time, bool hold, double speed)
  {
    Intent intent;
    intent.header.stamp = time;
    intent.identity.session_id = state_.identity.session_id;
    intent.identity.arm_id = state_.identity.arm_id;
    intent.identity.run_id = state_.identity.run_id;
    intent.hold = hold;
    intent.speed_cap_mps = speed;
    intents_->publish(intent);
  }

  void publish_request(const rclcpp::Time & time, double speed, double steering)
  {
    Request request;
    request.command.header.stamp = time;
    request.command.header.frame_id = "base_link";
    request.command.drive.speed = speed;
    request.command.drive.steering_angle = steering;
    request.source = "lane_tracker";
    request.identity.session_id = state_.identity.session_id;
    request.identity.arm_id = state_.identity.arm_id;
    request.identity.run_id = state_.identity.run_id;
    request.lane_source.stamp = lane_.stamp;
    requests_->publish(request);
  }

  void finish_authoritative()
  {
    state_.outcome = authority_->revoked_outcome;
    state_.reason = authority_->revoked_reason;
    state_.phase = state_.outcome == Drive::Result::COMPLETED ? "completed" :
      state_.outcome == Drive::Result::CANCELLED ? "cancelled" : "faulted";
    auto result = std::make_shared<Drive::Result>();
    result->outcome = state_.outcome;
    result->reason = state_.reason;
    result->run_id = state_.identity.run_id;
    result->progress_m = state_.progress_m;
    if (state_.outcome == Drive::Result::COMPLETED) {
      goal_->succeed(result);
    } else if (state_.outcome == Drive::Result::CANCELLED && goal_->is_canceling()) {
      goal_->canceled(result);
    } else {
      // Direct Stop has no action cancellation transition.
      goal_->abort(result);
    }
    state_.header.stamp = now();
    results_->publish(state_);
    remove_pending_terminal();
    goal_.reset();
    qualification_.reset();
    if (basic_course_) {
      basic_course_->end();
    }
    terminal_driver_.reset();
  }

  Status state_;
  std::optional<Authority> authority_;
  Sample<Lane::ConstSharedPtr> lane_;
  Sample<Assessment> assessment_;
  Sample<Motion> motion_;
  std::shared_ptr<GoalHandle> goal_;
  std::optional<PendingTerminalRequest> pending_;
  std::optional<TerminalDriver> terminal_driver_;
  int64_t recent_motion_{0};
  int64_t previous_publish_{0};
  double last_speed_{0.0};

  TrackerConfig tracking_config_{};
  std::shared_ptr<Tracker> tracker_;
  QualificationLimits qualification_limits_{};
  std::optional<QualificationPolicy> qualification_;
  std::unique_ptr<BasicCourse> basic_course_;
  double timeout_{};

  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;
  rclcpp::Subscription<Assessment>::SharedPtr assessment_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Authority>::SharedPtr authority_sub_;
  rclcpp::Publisher<Intent>::SharedPtr intents_;
  rclcpp::Publisher<Request>::SharedPtr requests_;
  rclcpp::Publisher<Status>::SharedPtr statuses_;
  rclcpp::Publisher<Status>::SharedPtr results_;
  rclcpp::CallbackGroup::SharedPtr control_group_;
  rclcpp::Client<Register>::SharedPtr register_;
  rclcpp::Client<Cancel>::SharedPtr cancel_;
  rclcpp::Client<Complete>::SharedPtr complete_;
  rclcpp::Client<Fault>::SharedPtr fault_;
  rclcpp_action::Server<Drive>::SharedPtr action_;
  rclcpp::TimerBase::SharedPtr timer_;
};

std::shared_ptr<rclcpp::Node> make_practice_mission(const rclcpp::NodeOptions & options)
{
  return std::make_shared<PracticeMission>(options);
}
}  // namespace uamc
