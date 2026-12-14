#ifndef UAMC_AUTHORITY__MOTION_AUTHORITY_NODE_HPP_
#define UAMC_AUTHORITY__MOTION_AUTHORITY_NODE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <map>
#include <optional>
#include <string>
#include <utility>
#include <variant>

#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_reply.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_course/course_route.hpp"
#include "uamc_interfaces/msg/run_identity.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/reset_authority.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_perception/sample.hpp"
#include "uamc_task/task_definition.hpp"
#include "authority_rules.hpp"

namespace uamc::authority
{
using AuthorityStatus = uamc_interfaces::msg::AuthorityStatusV2;
using Authorized = uamc_interfaces::msg::AuthorizedDriveV2;
using Backend = uamc_interfaces::msg::BackendStatus;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Scan = sensor_msgs::msg::LaserScan;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using ArmAuthority = uamc_interfaces::srv::ArmAuthority;
using ResetAuthority = uamc_interfaces::srv::ResetAuthority;
using StopAuthority = uamc_interfaces::srv::StopAuthority;
using RegisterRun = uamc_interfaces::srv::RegisterRun;
using CancelRun = uamc_interfaces::srv::CancelRun;
using CompleteRun = uamc_interfaces::srv::CompleteRun;
using FaultRun = uamc_interfaces::srv::FaultRun;
using Outcome = uamc_interfaces::action::DrivePractice::Result;
using Reply = uamc_interfaces::msg::AuthorityReply;

class MotionAuthority : public rclcpp::Node
{
public:
  explicit MotionAuthority(const rclcpp::NodeOptions & options);

private:
  enum class FinishEvidence {Invalid, AwaitingSources, Qualified};

  struct PendingRequest
  {
    Request::ConstSharedPtr value;
    SteadyClock::time_point received;
  };

  struct Disarmed
  {
  };

  struct Faulted
  {
    std::string reason;
  };

  struct Armed
  {
    std::string arm_id;
    std::string backend_session_id;
    bool backend_session_changed{false};
  };

  struct Reserved
  {
    std::string arm_id;
    std::string run_id;
    std::string backend_session_id;
    bool backend_session_changed{false};
    SteadyClock::time_point deadline{};
    std::optional<SteadyClock::time_point> run_deadline;
    Sample<TaskState> task_state;
  };

  struct Active
  {
    std::string arm_id;
    std::string run_id;
    std::string backend_session_id;
    bool backend_session_changed{false};
    SteadyClock::time_point activated_at{};
    std::optional<SteadyClock::time_point> run_deadline;
    std::optional<SteadyClock::time_point> unmatched_since;
    std::optional<SteadyClock::time_point> state_unmatched_since;
    std::optional<int64_t> finish_hold_since;
    std::optional<int64_t> finish_dwell_since;
    bool finish_dwell_complete{false};
    Sample<Intent> intent;
    // The intent before `intent`, kept to join the state it matched (see joined_intent).
    Sample<Intent> previous_intent;
    Sample<TaskState> task_state;
    Sample<Assessment> candidate;
    Sample<Assessment> proven_finish;
    std::deque<PendingRequest> requests;
  };

  using Phase = std::variant<Disarmed, Faulted, Armed, Reserved, Active>;

  // Phase inspection and ROS status derivation.
  bool is_disarmed() const {return std::holds_alternative<Disarmed>(phase_);}
  bool is_faulted() const {return std::holds_alternative<Faulted>(phase_);}
  bool is_armed() const
  {
    return std::holds_alternative<Armed>(phase_) ||
      std::holds_alternative<Reserved>(phase_) ||
      std::holds_alternative<Active>(phase_);
  }
  bool is_reserved() const {return std::holds_alternative<Reserved>(phase_);}
  bool is_active() const {return std::holds_alternative<Active>(phase_);}
  std::string current_arm_id() const;
  std::string current_run_id() const;
  const std::string & current_backend_session_id() const;
  void mark_backend_session_changed();
  AuthorityStatus build_status(
    const rclcpp::Time & stamp, bool permitted, const std::string & reason) const;

  // Run control and publication.
  void revoke(uint8_t outcome, const std::string & reason);
  void output(double speed, double steering, const std::string & reason, bool mission_hold = false);
  bool current_session(const std::string & session, Reply & reply);
  void finish_reply(Reply & reply);
  void arm_service(const std::string & session, uint64_t revision, bool arm, Reply & reply);
  void stop_service(const std::string & session, Reply & reply);
  void cancel_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply);
  bool matches_run_identity(const uamc_interfaces::msg::RunIdentity & identity) const;
  bool matches_reservation_identity(const uamc_interfaces::msg::RunIdentity & identity) const;
  void register_service(const uamc_interfaces::msg::RunIdentity & identity, Reply & reply);

  // Input freshness, provenance and permission.
  static bool contains(const std::deque<int64_t> & history, const Time & stamp);
  static bool source_gap(const Time & previous, const Time & next, double max_gap);
  void receive_backend(const Backend & message);
  void receive_recorder(const Recorder & message);
  template<typename Message>
  void update_readiness(
    Sample<Message> & sample, const Message & message, bool same_source, double timeout);
  void receive_intent(const Intent & message);
  void receive_task_state(const TaskState & message);
  bool task_state_current(const Active & active, int64_t ros_now) const;
  std::optional<Intent> joined_intent(const Active & active, int64_t ros_now) const;
  bool task_intent_joined(const Active & active, int64_t ros_now) const;
  const std::deque<int64_t> * source_history(uamc::task::Source source) const;
  void await_task_join(
    Active & active, SteadyClock::time_point wall, int64_t ros_now, const std::string & reason);
  bool request_in_epoch(const Active & active, const Request & request) const;
  void receive_request(Request::ConstSharedPtr message);
  void receive_assessment(const Assessment & message);
  double stopping_distance(double speed) const;
  bool has_motion(int64_t ros_now) const;
  bool valid_motion(const Motion & motion) const;
  std::string blocker(int64_t ros_now, bool check_starting) const;
  std::string capability_blocker(int64_t ros_now, bool check_starting) const;
  bool expire_run_deadline(SteadyClock::time_point wall);
  void tick();
  const ReferenceInput * request_reference(const Request & request) const;
  const PendingRequest * find_request(const Active & active, const Time & stamp) const;
  bool request_current(
    const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const;
  const Request * request_for(
    const Active & active, const Assessment & assessment,
    int64_t ros_now, SteadyClock::time_point wall) const;
  void observe_candidate_sources();
  static bool matches_assessment(const Request & request, const Assessment & assessment);
  static bool covers_stopping_distance(const Assessment & assessment, double needed);
  bool allows_unobserved_corridor(const Assessment & assessment, double needed) const;
  void authorize_run(int64_t ros_now, SteadyClock::time_point wall, double dt);
  double braking_speed(double distance) const;
  void missing_after_activation(const Active & active, const std::string & reason);

  template<typename Message>
  void update_finish_input(
    Sample<Message> & sample, Message message, const Time & stamp, double max_gap)
  {
    const auto ros_now = now().nanoseconds();
    if (source_gap(sample.stamp, stamp, max_gap)) {
      invalidate_finish_dwell();
    }
    // Recheck before renewal to detect expired evidence and after it to catch
    // invalidating deliveries even if another sample restores it before tick.
    recheck_finish_dwell(ros_now);
    sample.update(std::move(message), stamp);
    recheck_finish_dwell(ros_now);
  }

  // Continuous measured proof for completion.
  bool finish_awaited(const Active & active, int64_t ros_now) const;
  bool finish_marker(const Active & active, int64_t ros_now) const;
  bool finish_route(const Active & active, int64_t ros_now) const;
  bool finish_bay(const Active & active, int64_t ros_now) const;
  void receive_motion(const Motion & message);
  void invalidate_finish_dwell();
  void recheck_finish_dwell(int64_t ros_now);
  FinishEvidence finish_assessment(
    const Active & active, const Sample<Assessment> & sample, int64_t ros_now) const;
  FinishEvidence check_finish_evidence(int64_t ros_now);
  void terminal_service(const uamc_interfaces::msg::RunIdentity & identity, uint64_t revision,
    const std::string & reason, bool complete, Reply & reply);

  std::string session_id_;
  Phase phase_{Disarmed{}};
  uint64_t revision_{1};
  std::string backend_session_id_;
  bool ready_{false};
  std::string revoked_run_id_;
  uint8_t revoked_outcome_{};
  std::string revoked_reason_;
  uint64_t sequence_{};
  int64_t clock_ros_{};
  std::atomic<bool> clock_reset_{false};
  const uamc::task::TaskDefinition * task_{};
  bool needs_task_state_{false};
  bool allow_unobserved_stopping_corridor_{false};
  bool needs_course_{false};
  SteadyClock::time_point clock_advanced_{};
  double speed_{};
  double max_speed_{};
  double max_steering_{};
  double acceleration_{};
  double deceleration_{};
  double sensor_timeout_{};
  double command_timeout_{};
  double run_deadline_s_{};
  double clock_timeout_{};
  double margin_{};
  double standstill_speed_{};
  double standstill_dwell_{};
  double stop_near_{};
  double stop_far_{};
  double finish_near_{};
  double finish_far_{};
  // The task definition's finish rule with its band as configured for this session.
  uamc::task::FinishRule finish_rule_;
  ReferenceSources references_;
  std::optional<uamc_course::CourseRoute> route_;
  std::unique_ptr<tf2_ros::Buffer> transforms_;
  std::unique_ptr<tf2_ros::TransformListener> listener_;
  std::optional<BayArea> bay_;
  CarFootprint car_{};
  std::string route_id_;
  Sample<bool> route_feed_;
  Sample<uamc_interfaces::msg::RouteProgress> route_progress_;
  double route_finish_tolerance_m_{0.20};
  std::string session_environment_;
  std::map<uamc::task::Capability, std::string> capability_providers_;
  Sample<bool> camera_frame_;
  Sample<bool> signal_envelope_;
  Sample<bool> zone_envelope_;
  Sample<bool> bay_envelope_;
  Sample<bool> scan_;
  std::deque<int64_t> scan_history_;
  std::deque<int64_t> course_history_;
  Sample<Backend> backend_;
  Sample<Motion> motion_;
  Sample<Recorder> recorder_;
  Sample<CourseFeatures> course_;
  Sample<Assessment> starting_;

  rclcpp::Subscription<uamc_interfaces::msg::RouteProgress>::SharedPtr route_sub_;
  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;  // the `Source::LaneTracker` reference
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr camera_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::SignalObservation>::SharedPtr signal_envelope_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::ZoneObservation>::SharedPtr zone_envelope_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::BayObservation>::SharedPtr bay_envelope_sub_;
  rclcpp::Subscription<Backend>::SharedPtr backend_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Recorder>::SharedPtr recorder_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<TaskState>::SharedPtr task_state_sub_;
  rclcpp::Subscription<CourseFeatures>::SharedPtr course_sub_;
  rclcpp::Subscription<Request>::SharedPtr request_sub_;
  rclcpp::Subscription<Assessment>::SharedPtr assessment_sub_;
  rclcpp::Publisher<AuthorityStatus>::SharedPtr status_;
  rclcpp::Publisher<Authorized>::SharedPtr authorized_;
  rclcpp::Service<ArmAuthority>::SharedPtr arm_authority_;
  rclcpp::Service<ResetAuthority>::SharedPtr reset_authority_;
  rclcpp::Service<StopAuthority>::SharedPtr stop_authority_;
  rclcpp::Service<RegisterRun>::SharedPtr register_run_;
  rclcpp::Service<CancelRun>::SharedPtr cancel_run_;
  rclcpp::Service<CompleteRun>::SharedPtr complete_run_;
  rclcpp::Service<FaultRun>::SharedPtr fault_run_;
  rclcpp::JumpHandler::SharedPtr clock_jump_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace uamc::authority

#endif  // UAMC_AUTHORITY__MOTION_AUTHORITY_NODE_HPP_
