#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <future>
#include <iterator>
#include <limits>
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
#include "uamc_practice/sample.hpp"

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
    wheelbase_ = declare_parameter("wheelbase", 0.232);
    lookahead_ = declare_parameter("lookahead_m", 0.4);
    const auto max_speed = declare_parameter("max_speed", 0.24);
    cruise_speed_ = declare_parameter("cruise_speed_mps", max_speed);
    max_steering_ = declare_parameter("max_steering", 0.5);
    timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    stop_target_ = declare_parameter("stop_target_m", 0.22);
    stop_near_ = declare_parameter("stop_near_m", 0.12);
    stop_far_ = declare_parameter("stop_far_m", 0.32);
    standstill_speed_ = declare_parameter("standstill_speed_mps", 0.015);
    standstill_dwell_ = declare_parameter("standstill_dwell_s", 0.45);
    const double positive_limits[] = {
      wheelbase_, lookahead_, max_speed, cruise_speed_, max_steering_, timeout_, stop_near_,
      stop_target_, stop_far_, standstill_speed_, standstill_dwell_
    };
    if (state_.session_id.empty() ||
      !std::all_of(std::begin(positive_limits), std::end(positive_limits),
        [](double limit) {return std::isfinite(limit) && limit > 0.0;}) ||
      cruise_speed_ > max_speed || max_steering_ >= 1.4 ||
      stop_target_ <= stop_near_ || stop_far_ <= stop_target_)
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
        if (goal != goal_ || terminal_ || terminal_accepted_ || !control_->service_is_ready()) {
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

  bool reserve_start(const std::string & arm_id, const std::string & run_id)
  {
    if (!control_->service_is_ready()) {
      return false;
    }
    auto response = control_->async_send_request(
      authority_request(Control::Request::REGISTER, arm_id, run_id));
    if (response.wait_for(180ms) != std::future_status::ready) {
      control_->remove_pending_request(response);
      // A timed-out registration can still arrive at authority. Without an
      // admitted goal this mission publishes no run intent, so that reservation
      // never gains motion permission and expires in the authority watchdog.
      RCLCPP_WARN(get_logger(), "Start reservation reply timed out for run %s", run_id.c_str());
      return false;
    }
    return response.get()->accepted;
  }

  void request_terminal(uint8_t operation, const std::string & reason)
  {
    if (terminal_) {
      if (terminal_->wait_for(0ms) != std::future_status::ready) {
        if (SteadyClock::now() - terminal_sent_ <= 180ms) {
          return;
        }
        control_->remove_pending_request(*terminal_);
      } else if (terminal_->get()->accepted) {
        terminal_accepted_ = true;
      }
      terminal_.reset();
    }
    if (!terminal_accepted_ && control_->service_is_ready()) {
      // Keep publishing the hold lease while authority handles this request.
      // Repeated requests cannot revoke a newer run because both IDs must match.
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
    if (!reserve_start(goal.arm_id, run)) {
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
    standstill_start_ = 0;
    saw_moving_approach_ = false;
    hold_ = false;
    hold_steering_ = 0.0;
    previous_publish_ = 0;
    terminal_accepted_ = false;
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
      standstill_start_ = 0;
      recent_motion_ = 0;
      return;
    }
    const double dt = (current - recent_motion_) * 1e-9;
    if (recent_motion_ && dt <= timeout_) {
      state_.progress_m += 0.5 * (last_speed_ + message.speed_mps) * dt;
    } else {
      standstill_start_ = 0;
    }
    recent_motion_ = current;
    last_speed_ = message.speed_mps;
    if (!hold_ || message.speed_mps > standstill_speed_) {
      standstill_start_ = 0;
    } else if (!standstill_start_) {
      standstill_start_ = current;
    }
  }

  std::optional<double> lane_steering(const Lane & lane) const
  {
    if (!lane.valid || lane.path.header.frame_id != "base_link" || lane.path.poses.empty()) {
      return std::nullopt;
    }
    auto target = std::lower_bound(lane.path.poses.begin(), lane.path.poses.end(), lookahead_,
      [](const auto & point, double range) {return point.pose.position.x < range;});
    if (target == lane.path.poses.end()) {
      --target;
    }
    double x = target->pose.position.x;
    double y = target->pose.position.y;
    if (target != lane.path.poses.begin() && x > lookahead_) {
      const auto & previous = std::prev(target)->pose.position;
      const double fraction = (lookahead_ - previous.x) / (x - previous.x);
      y = previous.y + (y - previous.y) * fraction;
      x = lookahead_;
    }
    if (!std::isfinite(x) || !std::isfinite(y) || x <= 0.0) {
      return std::nullopt;
    }
    return std::clamp(std::atan2(2.0 * wheelbase_ * y, x*x + y*y), -max_steering_, max_steering_);
  }

  void tick()
  {
    if (goal_ && authority_ && authority_->revoked_run_id == state_.run_id) {
      finish_authoritative();
    }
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
    const auto desired = lane_.current(now_ns, timeout_) ? lane_steering(**lane_.value) : std::nullopt;
    if (!desired) {
      publish_intent(ros_now, true, 0.0);
      return;
    }
    const bool assessed = assessment_.current(now_ns, timeout_) &&
      current_stamp(assessment_.value->header.stamp, now_ns, timeout_);
    const bool occupied = assessed && assessment_.value->coverage == Assessment::OCCUPIED &&
      std::isfinite(assessment_.value->nearest_separation_m);
    const bool fresh_motion = motion_.current(now_ns, timeout_) && motion_.value->valid &&
      std::isfinite(motion_.value->speed_mps);
    const double separation = occupied ? assessment_.value->nearest_separation_m :
      std::numeric_limits<double>::infinity();

    if (assessed && !occupied) {
      saw_moving_approach_ = false;
      standstill_start_ = 0;
    } else if (occupied && fresh_motion && motion_.value->speed_mps > standstill_speed_) {
      saw_moving_approach_ = true;
    }
    if (!hold_ && separation <= stop_target_) {
      hold_ = true;
      hold_steering_ = assessment_.value->steering_rad;
      hold_started_ = now_ns;
      state_.phase = "stopping";
      state_.reason = "Holding for measured standstill in front of obstacle";
    }

    const double speed = hold_ ? 0.0 :
      std::min(cruise_speed_, std::max(0.055, 1.3 * (separation - stop_target_)));
    publish_intent(ros_now, hold_, speed);
    publish_request(ros_now, speed, hold_ ? hold_steering_ : *desired);
    auto feedback = std::make_shared<Drive::Feedback>();
    feedback->phase = state_.phase;
    feedback->reason = state_.reason;
    feedback->progress_m = state_.progress_m;
    if (goal_->is_active()) {
      goal_->publish_feedback(feedback);
    }

    if (!hold_) {
      return;
    }
    if (assessed && stamp_ns(assessment_.value->request_stamp) > hold_started_ && !occupied) {
      request_terminal(Control::Request::FAULT, "In-path obstacle evidence lost while stopping");
      return;
    }
    const bool dwell = standstill_start_ && fresh_motion &&
      (stamp_ns(motion_.stamp) - standstill_start_) * 1e-9 >= standstill_dwell_;
    if (occupied && dwell) {
      const bool finish = saw_moving_approach_ && separation >= stop_near_ && separation <= stop_far_;
      request_terminal(finish ? Control::Request::COMPLETE : Control::Request::FAULT,
        finish ? "Obstacle confirmed within stop range at measured standstill" :
        "Obstacle stop lacks a measured approach or is outside the declared stop range");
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
  }

  Status state_;
  std::optional<Authority> authority_;
  Sample<Lane::ConstSharedPtr> lane_;
  Sample<Assessment> assessment_;
  Sample<Motion> motion_;
  std::shared_ptr<GoalHandle> goal_;
  std::optional<ControlFuture> terminal_;
  SteadyClock::time_point terminal_sent_;
  bool terminal_accepted_{false};
  int64_t recent_motion_{0};
  int64_t standstill_start_{0};
  int64_t hold_started_{0};
  int64_t previous_publish_{0};
  double last_speed_{0.0};
  bool saw_moving_approach_{false};
  bool hold_{false};
  double hold_steering_{0.0};

  double wheelbase_{};
  double lookahead_{};
  double cruise_speed_{};
  double max_steering_{};
  double timeout_{};
  double stop_near_{};
  double stop_target_{};
  double stop_far_{};
  double standstill_speed_{};
  double standstill_dwell_{};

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
