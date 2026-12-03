#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iterator>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status.hpp"
#include "uamc_interfaces/msg/drive_intent.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_interfaces/srv/change_authority.hpp"
#include "uamc_practice/lane_steering.hpp"
#include "uamc_practice/qualification_policy.hpp"
#include "uamc_practice/sample.hpp"
#include "uamc_practice/terminal_driver.hpp"

namespace uamc
{
using namespace std::chrono_literals;
using Drive = uamc_interfaces::action::DrivePractice;
using Authority = uamc_interfaces::msg::AuthorityStatus;
using Assessment = uamc_interfaces::msg::StoppingAssessment;
using Control = uamc_interfaces::srv::ChangeAuthority;
using Lane = uamc_interfaces::msg::LaneObservation;
using Intent = uamc_interfaces::msg::DriveIntent;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Request = uamc_interfaces::msg::DriveRequest;
using Status = uamc_interfaces::msg::MissionStatus;
using GoalHandle = rclcpp_action::ServerGoalHandle<Drive>;
using ControlFuture = rclcpp::Client<Control>::FutureAndRequestId;

class PracticeMission : public rclcpp::Node
{
public:
  PracticeMission() : Node("practice_mission")
  {
    state_.session_id = declare_parameter("session_id", std::string{});
    state_.task = "obstacle_stop";
    state_.phase = "idle";
    state_.reason = "Waiting for Arm and Start";
    tracking_limits_.wheelbase_m = declare_parameter("wheelbase", 0.232);
    tracking_limits_.lookahead_m = declare_parameter("lookahead_m", 0.4);
    const auto max_speed = declare_parameter("max_speed", 0.24);
    qualification_limits_.cruise_speed_mps = declare_parameter("cruise_speed_mps", max_speed);
    tracking_limits_.max_steering_rad = declare_parameter("max_steering", 0.5);
    timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    qualification_limits_.stop_target_m = declare_parameter("stop_target_m", 0.22);
    qualification_limits_.stop_near_m = declare_parameter("stop_near_m", 0.12);
    qualification_limits_.stop_far_m = declare_parameter("stop_far_m", 0.32);
    qualification_limits_.standstill_speed_mps = declare_parameter("standstill_speed_mps", 0.015);
    qualification_limits_.standstill_dwell_s = declare_parameter("standstill_dwell_s", 0.45);
    const double positive_limits[] = {
      tracking_limits_.wheelbase_m, tracking_limits_.lookahead_m, max_speed,
      qualification_limits_.cruise_speed_mps, tracking_limits_.max_steering_rad, timeout_,
      qualification_limits_.stop_near_m, qualification_limits_.stop_target_m,
      qualification_limits_.stop_far_m, qualification_limits_.standstill_speed_mps,
      qualification_limits_.standstill_dwell_s
    };
    if (state_.session_id.empty() ||
      !std::all_of(std::begin(positive_limits), std::end(positive_limits),
        [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      qualification_limits_.cruise_speed_mps > max_speed ||
      tracking_limits_.max_steering_rad >= 1.4 ||
      qualification_limits_.stop_target_m <= qualification_limits_.stop_near_m ||
      qualification_limits_.stop_far_m <= qualification_limits_.stop_target_m)
    {
      throw std::invalid_argument("Invalid simulated mission profile or session");
    }

    intents_ = create_publisher<Intent>("/mission/intent", 5);
    requests_ = create_publisher<Request>("/drive/request", 5);
    statuses_ = create_publisher<Status>("/mission/status", 10);
    results_ = create_publisher<Status>("/mission/result", rclcpp::QoS(10).transient_local());

    lane_sub_ = create_subscription<Lane>("/perception/lane", 5, [this](Lane::ConstSharedPtr message) {
      lane_.update(message, message->path.header.stamp);
    });
    assessment_sub_ = create_subscription<Assessment>("/perception/stopping", 10,
      [this](const Assessment & message) {
        if (goal_ && message.session_id == state_.session_id &&
          message.arm_id == state_.arm_id && message.run_id == state_.run_id)
        {
          assessment_.update(message, message.request_stamp);
        }
      });
    motion_sub_ = create_subscription<Motion>("/feedback/motion", 10,
      [this](const Motion & message) {observe_motion(message);});
    authority_sub_ = create_subscription<Authority>("/authority/status", 10,
      [this](const Authority & message) {
        if (message.session_id == state_.session_id) {
          authority_ = message;
        }
      });

    // The bounded registration wait is specific to Start. Its authority
    // reply must arrive before goal admission. The reply callback runs on
    // another executor thread, and the independent Stop remains available.
    control_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
    control_ = create_client<Control>("/authority/control", rclcpp::ServicesQoS(), control_group_);
    action_ = rclcpp_action::create_server<Drive>(
      this, "/mission/drive_practice",
      [this](const rclcpp_action::GoalUUID & uuid, std::shared_ptr<const Drive::Goal> goal) {
        return admit(uuid, *goal);
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        if (goal != goal_ || !terminal_driver_->can_request() || !control_->service_is_ready()) {
          return rclcpp_action::CancelResponse::REJECT;
        }
        request_terminal(Control::Request::STOP, "Action cancellation");
        return rclcpp_action::CancelResponse::ACCEPT;
      },
      [this](const std::shared_ptr<GoalHandle> goal) {
        goal_ = goal;
        tick();
      });
    timer_ = create_wall_timer(30ms, [this]() {tick();});
  }

private:
  Control::Request::SharedPtr authority_request(
    uint8_t operation, const std::string & arm_id, const std::string & run_id,
    const std::string & reason = "") const
  {
    auto request = std::make_shared<Control::Request>();
    request->session_id = state_.session_id;
    request->arm_id = arm_id;
    request->run_id = run_id;
    request->operation = operation;
    request->reason = reason;
    return request;
  }

  std::optional<std::uint64_t> reserve_start(const std::string & arm_id, const std::string & run_id)
  {
    if (!control_->service_is_ready()) {
      return std::nullopt;
    }
    auto response = control_->async_send_request(
      authority_request(Control::Request::REGISTER, arm_id, run_id));
    if (response.wait_for(180ms) != std::future_status::ready) {
      control_->remove_pending_request(response);
      // A timed-out registration can still arrive at authority. Without an
      // admitted goal this mission publishes no run intent, so that reservation
      // never gains motion permission and expires in the authority watchdog.
      RCLCPP_WARN(get_logger(), "Start reservation reply timed out for run %s", run_id.c_str());
      return std::nullopt;
    }
    const auto reply = response.get();
    if (!reply->accepted || reply->session_id != state_.session_id || reply->arm_id != arm_id) {
      return std::nullopt;
    }
    return reply->revision;
  }

  void poll_terminal_reply()
  {
    if (!terminal_) {
      return;
    }
    if (terminal_->wait_for(0ms) == std::future_status::ready) {
      terminal_driver_->observe_reply(terminal_->get()->accepted);
    } else {
      if (SteadyClock::now() - terminal_sent_ <= 180ms) {
        return;
      }
      control_->remove_pending_request(*terminal_);
      terminal_driver_->observe_reply(false);
    }
    terminal_.reset();
  }

  void request_terminal(uint8_t operation, const std::string & reason)
  {
    if (control_->service_is_ready() && terminal_driver_->begin_request()) {
      // Finish and fault requests follow a zero-speed hold. Repeated requests
      // cannot withdraw a newer run because both run and arm must match.
      terminal_sent_ = SteadyClock::now();
      terminal_.emplace(control_->async_send_request(
        authority_request(operation, state_.arm_id, state_.run_id, reason)));
    }
  }

  rclcpp_action::GoalResponse admit(const rclcpp_action::GoalUUID & uuid, const Drive::Goal & goal)
  {
    if (goal_ || goal.session_id != state_.session_id || goal.task != state_.task ||
      goal.arm_id.empty())
    {
      return rclcpp_action::GoalResponse::REJECT;
    }
    const std::string run = rclcpp_action::to_string(uuid);
    const auto registration_revision = reserve_start(goal.arm_id, run);
    if (!registration_revision) {
      return rclcpp_action::GoalResponse::REJECT;
    }
    state_.run_id = run;
    state_.arm_id = goal.arm_id;
    state_.phase = "driving";
    state_.reason = "Tracking camera lane";
    state_.outcome = 0;
    state_.progress_m = 0.0;
    assessment_ = Sample<Assessment>{};
    recent_motion_ = 0;
    last_speed_ = 0.0;
    qualification_.emplace(qualification_limits_);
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
      qualification_->observe_motion(std::nullopt, false);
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
    qualification_->observe_motion(MeasuredMotion{current, message.speed_mps}, continuous);
  }

  void tick()
  {
    if (goal_ && authority_ && terminal_driver_->confirm_revoked(
        authority_->revision, authority_->arm_id, authority_->revoked_run_id))
    {
      finish_authoritative();
    }
    poll_terminal_reply();
    const auto ros_now = now();
    state_.header.stamp = ros_now;
    statuses_->publish(state_);
    if (goal_ && goal_->is_canceling()) {
      // Stop renewal even if the scoped Stop cannot be delivered.
      request_terminal(Control::Request::STOP, "Action cancellation");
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
        desired = lane_steering(lane.path.poses, tracking_limits_,
          [](const auto & point) -> const auto & {return point.pose.position;});
      }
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
        stamp_ns(sample.request_stamp), std::nullopt, sample.steering_rad};
      if (sample.coverage == Assessment::OCCUPIED && std::isfinite(sample.nearest_separation_m)) {
        assessment->occupied_separation_m = sample.nearest_separation_m;
      }
    }
    std::optional<MeasuredMotion> fresh_motion;
    if (motion_.current(now_ns, timeout_) && motion_.value->valid &&
      std::isfinite(motion_.value->speed_mps))
    {
      fresh_motion = MeasuredMotion{stamp_ns(motion_.stamp), motion_.value->speed_mps};
    }
    const auto decision = qualification_->step(now_ns, assessment, fresh_motion);
    if (decision.began_hold) {
      state_.phase = "stopping";
      state_.reason = "Holding for measured standstill in front of obstacle";
    } else if (decision.state == TaskState::Travel && state_.phase == "stopping") {
      state_.phase = "driving";
      state_.reason = "Tracking camera lane";
    }

    publish_intent(ros_now, decision.state != TaskState::Travel, decision.speed_mps);
    publish_request(ros_now, decision.speed_mps, decision.hold_steering_rad.value_or(*desired));
    auto feedback = std::make_shared<Drive::Feedback>();
    feedback->phase = state_.phase;
    feedback->reason = state_.reason;
    feedback->progress_m = state_.progress_m;
    if (goal_->is_active()) {
      goal_->publish_feedback(feedback);
    }

    drive_terminal(decision);
  }

  void drive_terminal(const TaskDecision & decision)
  {
    if (decision.state == TaskState::Finish) {
      request_terminal(
        Control::Request::COMPLETE, "Obstacle confirmed within stop range at measured standstill");
    } else if (decision.fault) {
      switch (*decision.fault) {
        case TaskFault::ObstacleLost:
          request_terminal(Control::Request::FAULT, "In-path obstacle evidence lost while stopping");
          break;
        case TaskFault::StopCriteriaUnmet:
          request_terminal(
            Control::Request::FAULT,
            "Obstacle stop lacks a measured approach or is outside the declared stop range");
          break;
        case TaskFault::RequiredEvidenceLost:
          request_terminal(Control::Request::FAULT, "Required task observations or motion lost");
          break;
      }
    }
  }

  void publish_intent(const rclcpp::Time & time, bool hold, double speed)
  {
    Intent intent;
    intent.header.stamp = time;
    intent.session_id = state_.session_id;
    intent.arm_id = state_.arm_id;
    intent.run_id = state_.run_id;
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
    request.session_id = state_.session_id;
    request.arm_id = state_.arm_id;
    request.run_id = state_.run_id;
    request.lane_stamp = lane_.stamp;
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
    result->run_id = state_.run_id;
    result->progress_m = state_.progress_m;
    if (goal_->is_canceling()) {
      goal_->canceled(result);
    } else if (state_.outcome == Drive::Result::COMPLETED) {
      goal_->succeed(result);
    } else {
      // Direct Stop has no action cancellation transition.
      goal_->abort(result);
    }
    state_.header.stamp = now();
    results_->publish(state_);
    if (terminal_) {
      control_->remove_pending_request(*terminal_);
      terminal_.reset();
    }
    goal_.reset();
    qualification_.reset();
    terminal_driver_.reset();
  }

  Status state_;
  std::optional<Authority> authority_;
  Sample<Lane::ConstSharedPtr> lane_;
  Sample<Assessment> assessment_;
  Sample<Motion> motion_;
  std::shared_ptr<GoalHandle> goal_;
  std::optional<ControlFuture> terminal_;
  SteadyClock::time_point terminal_sent_;
  std::optional<TerminalDriver> terminal_driver_;
  int64_t recent_motion_{0};
  int64_t previous_publish_{0};
  double last_speed_{0.0};

  TrackingLimits tracking_limits_{};
  QualificationLimits qualification_limits_{};
  std::optional<QualificationPolicy> qualification_;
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
  rclcpp::Client<Control>::SharedPtr control_;
  rclcpp_action::Server<Drive>::SharedPtr action_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto mission = std::make_shared<uamc::PracticeMission>();
  rclcpp::executors::MultiThreadedExecutor executor(rclcpp::ExecutorOptions{}, 2);
  executor.add_node(mission);
  executor.spin();
  rclcpp::shutdown();
  return 0;
}
