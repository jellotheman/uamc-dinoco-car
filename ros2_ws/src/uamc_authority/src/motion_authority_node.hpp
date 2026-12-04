#ifndef UAMC_AUTHORITY__MOTION_AUTHORITY_NODE_HPP_
#define UAMC_AUTHORITY__MOTION_AUTHORITY_NODE_HPP_

#include <atomic>
#include <chrono>
#include <cstdint>
#include <deque>
#include <memory>
#include <optional>
#include <string>
#include <utility>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_reply.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/backend_status.hpp"
#include "uamc_interfaces/msg/basic_state_v2.hpp"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/drive_intent_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/run_identity.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/reset_authority.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_perception/sample.hpp"

namespace uamc::authority
{
using AuthorityStatus = uamc_interfaces::msg::AuthorityStatusV2;
using Authorized = uamc_interfaces::msg::AuthorizedDriveV2;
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
  template<typename Message>
  bool matches_run(const Message & message) const;
  template<typename Message>
  bool matches_reservation(const Message & message) const;
  void receive_backend(const Backend & message);
  void receive_recorder(const Recorder & message);
  template<typename Message>
  void update_readiness(
    Sample<Message> & sample, const Message & message, bool same_source, double timeout);
  void receive_intent(const Intent & message);
  void receive_basic_state(const BasicState & message);
  bool basic_state_current(int64_t ros_now) const;
  bool basic_intent_joined(int64_t ros_now) const;
  void await_basic_join(
    SteadyClock::time_point wall, int64_t ros_now, const std::string & reason);
  bool request_in_basic_epoch(const Request & request) const;
  void receive_request(Request::ConstSharedPtr message);
  void receive_assessment(const Assessment & message);
  double stopping_distance(double speed) const;
  bool has_motion(int64_t ros_now) const;
  bool valid_motion(const Motion & motion) const;
  std::string blocker(int64_t ros_now, bool check_starting) const;
  void tick();
  const PendingRequest * find_request(const Time & stamp) const;
  bool request_current(
    const PendingRequest & request, int64_t ros_now, SteadyClock::time_point wall) const;
  const Request * request_for(
    const Assessment & assessment, int64_t ros_now, SteadyClock::time_point wall) const;
  void observe_candidate_sources();
  static bool matches_assessment(const Request & request, const Assessment & assessment);
  static bool covers_stopping_distance(const Assessment & assessment, double needed);
  void authorize_run(int64_t ros_now, SteadyClock::time_point wall, double dt);
  double braking_speed(double distance) const;
  void missing_after_activation(const std::string & reason);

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
  bool basic_finish_hold(int64_t ros_now) const;
  bool basic_finish_marker(int64_t ros_now) const;
  void receive_motion(const Motion & message);
  void invalidate_finish_dwell();
  void recheck_finish_dwell(int64_t ros_now);
  FinishEvidence finish_assessment(const Sample<Assessment> & sample, int64_t ros_now) const;
  FinishEvidence check_finish_evidence(int64_t ros_now);
  void terminal_service(const uamc_interfaces::msg::RunIdentity & identity, uint64_t revision,
    const std::string & reason, bool complete, Reply & reply);

  AuthorityStatus state_;
  uint64_t sequence_{};
  int64_t clock_ros_{};
  std::atomic<bool> clock_reset_{false};
  bool backend_session_changed_{false};
  bool basic_{false};
  SteadyClock::time_point clock_advanced_{};
  std::string pending_run_id_;
  SteadyClock::time_point reservation_deadline_{};
  SteadyClock::time_point activated_at_{};
  std::optional<SteadyClock::time_point> unmatched_since_;
  std::optional<SteadyClock::time_point> basic_unmatched_since_;
  double speed_{};
  double max_speed_{};
  double max_steering_{};
  double acceleration_{};
  double deceleration_{};
  double sensor_timeout_{};
  double command_timeout_{};
  double clock_timeout_{};
  double margin_{};
  double standstill_speed_{};
  double standstill_dwell_{};
  std::optional<int64_t> finish_hold_since_;
  std::optional<int64_t> finish_dwell_since_;
  bool finish_dwell_complete_{false};
  double stop_near_{};
  double stop_far_{};
  double finish_near_{};
  double finish_far_{};
  std::string fault_reason_;
  Sample<bool> lane_;
  Sample<bool> scan_;
  std::deque<int64_t> lane_history_;
  std::deque<int64_t> scan_history_;
  std::deque<int64_t> course_history_;
  Sample<Backend> backend_;
  Sample<Motion> motion_;
  Sample<Recorder> recorder_;
  Sample<Intent> intent_;
  Sample<BasicState> basic_state_;
  Sample<CourseFeatures> course_;
  Sample<Assessment> starting_;
  Sample<Assessment> candidate_;
  Sample<Assessment> proven_finish_;
  std::deque<PendingRequest> requests_;

  rclcpp::Subscription<Lane>::SharedPtr lane_sub_;
  rclcpp::Subscription<Scan>::SharedPtr scan_sub_;
  rclcpp::Subscription<Backend>::SharedPtr backend_sub_;
  rclcpp::Subscription<Motion>::SharedPtr motion_sub_;
  rclcpp::Subscription<Recorder>::SharedPtr recorder_sub_;
  rclcpp::Subscription<Intent>::SharedPtr intent_sub_;
  rclcpp::Subscription<BasicState>::SharedPtr basic_sub_;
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
