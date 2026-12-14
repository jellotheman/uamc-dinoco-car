#include <algorithm>
#include <cstdlib>
#include <chrono>
#include <cstdint>
#include <future>
#include <optional>
#include <memory>
#include <limits>
#include <string>
#include <thread>

#include <vector>

#include "gtest/gtest.h"
#include "motion_authority.hpp"
#include "uamc_course/course_route.hpp"
#include "uamc_perception/sample.hpp"
#include "rosgraph_msgs/msg/clock.hpp"
#include "tf2_msgs/msg/tf_message.hpp"
#include <cmath>
#include "sensor_msgs/msg/laser_scan.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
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
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
#include "uamc_interfaces/srv/change_authority.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/reset_authority.hpp"
#include "uamc_interfaces/srv/register_run.hpp"
#include "uamc_interfaces/srv/complete_run.hpp"
#include "uamc_interfaces/srv/cancel_run.hpp"
#include "uamc_interfaces/srv/fault_run.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"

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
using Control = uamc_interfaces::srv::ChangeAuthority;
using Status = uamc_interfaces::msg::AuthorityStatusV2;
using Authorized = uamc_interfaces::msg::AuthorizedDriveV2;
using Backend = uamc_interfaces::msg::BackendStatus;
// BasicStateV2 only supplies the Basic phase numbers (TaskState.phase_id uses them).
using BasicState = uamc_interfaces::msg::BasicStateV2;
using TaskState = uamc_interfaces::msg::TaskState;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using Intent = uamc_interfaces::msg::DriveIntentV2;
using Lane = uamc_interfaces::msg::LaneObservation;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Request = uamc_interfaces::msg::DriveRequestV2;
using Scan = sensor_msgs::msg::LaserScan;
using Assessment = uamc_interfaces::msg::StoppingAssessmentV2;
using Outcome = uamc_interfaces::action::DrivePractice::Result;

// A Basic task state as mission publishes it: epoch counts the changes of epoch_since, the
// finish is awaited while the stop-at-finish phase holds, and the state is fault in FAULT.
TaskState basic_task_state(
  const builtin_interfaces::msg::Time & stamp, const uamc_interfaces::msg::RunIdentity & identity,
  std::uint8_t phase, bool hold, double progress, std::uint32_t epoch,
  const builtin_interfaces::msg::Time & epoch_since, const builtin_interfaces::msg::Time & camera,
  const builtin_interfaces::msg::Time & scan)
{
  TaskState state;
  state.header.stamp = stamp;
  state.header.frame_id = "base_link";
  state.identity = identity;
  state.task_id = "basic_heat";
  state.handler = "basic_policy";
  state.phase_id = phase;
  state.state = phase == BasicState::FAULT ? TaskState::STATE_FAULT :
    hold ? TaskState::STATE_HOLD : TaskState::STATE_TRAVEL;
  state.hold = hold;
  state.epoch = epoch;
  state.epoch_since = epoch_since;
  state.progress_m = progress;
  state.finish_status = phase == BasicState::STOP_AT_FINISH && hold ?
    TaskState::FINISH_IN_BAND : TaskState::FINISH_NOT_REACHED;
  state.sources.resize(2);
  state.sources[0].name = "camera";
  state.sources[0].source.stamp = camera;
  state.sources[1].name = "scan";
  state.sources[1].source.stamp = scan;
  return state;
}

class TerminalContinuity : public testing::Test
{
protected:
  enum class Delivery {InOrder, AssessmentBeforeRequest, AssessmentBeforeBoth};
  struct Renewal
  {
    Request request;
    Scan scan;
  };

  virtual int64_t control_period_ms() const {return 20;}
  virtual double standstill_dwell() const {return 0.20;}
  virtual double command_timeout() const {return 0.20;}
  virtual double sensor_timeout() const {return 0.15;}
  virtual bool use_sim_clock() const {return false;}
  virtual bool basic_task() const {return false;}
  virtual bool signal_task() const {return false;}
  virtual bool parking_task() const {return false;}
  bool route_task() const {return signal_task() || parking_task();}
  virtual bool activate_run() const {return true;}
  virtual bool auto_setup_phase() const {return true;}
  virtual bool allow_unobserved_stopping_corridor() const {return false;}
  virtual double run_deadline_s() const {return 0.0;}
  virtual bool qualified_providers() const {return true;}
  virtual std::string area_provider() const {return "truth_observer";}
  virtual std::string signal_provider() const {return "truth_observer";}
  virtual std::string session_environment() const {return "Simulation";}

  void SetUp() override
  {
    context_ = std::make_shared<rclcpp::Context>();
    rclcpp::InitOptions init;
    init.set_domain_id(test_domain_id(76));
    context_->init(0, nullptr, init);
    auto options = rclcpp::NodeOptions().context(context_);
    node_ = std::make_shared<rclcpp::Node>("terminal_continuity_fixture", options);
    options.parameter_overrides({
      {"session_id", "test_session"},
      {"wheelbase", 0.232}, {"max_steering", 0.5}, {"footprint_front", 0.30}, {"footprint_rear", 0.10},
      {"footprint_half_width", 0.125}, {"standstill_dwell_s", standstill_dwell()},
      {"command_timeout_s", command_timeout()}, {"control_period_ms", control_period_ms()},
      {"sensor_timeout_s", sensor_timeout()}, {"use_sim_time", use_sim_clock()},
      {"allow_unobserved_stopping_corridor", allow_unobserved_stopping_corridor()},
      {"run_deadline_s", run_deadline_s()},
      {"session_environment", session_environment()},
      {"capability_providers.camera_frames", qualified_providers() ? "camera" : "missing"},
      {"capability_providers.route_landmarks", area_provider()},
      {"capability_providers.signal_state", signal_provider()},
      {"capability_providers.conflict_occupancy", area_provider()},
      {"capability_providers.bay_occupancy", area_provider()},
      {"task", signal_task() ? "signal_junction" : parking_task() ? "parking" :
        basic_task() ? "basic_heat" : "obstacle_stop"},
      {"route_id", "route"}, {"parking_bay", "bay_s2"},
      {"graph_file", std::string(UAMC_COURSE_DATA_DIR) + "/Competition_track_graph.graphml"},
      {"overlay_file", std::string(UAMC_COURSE_DATA_DIR) + "/practice_intermediate_section_overlay.yaml"},
      {"route_start_id", parking_task() ? "start_bays" : "start_route"},
      {"route_via", parking_task() ? std::vector<std::string>{} : std::vector<std::string>{"318", "333"}},
      {"route_to", parking_task() ? "226" : "227"}, {"route_min_radius_m", 0.411}, {"route_spacing_m", 0.05}
    });
    options.use_clock_thread(false);
    authority_options_ = options;
    authority_ = uamc::make_motion_authority(options);
    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_unique<rclcpp::executors::SingleThreadedExecutor>(executor_options);
    executor_->add_node(node_);
    executor_->add_node(authority_);
    if (route_task()) {
      truth_node_ = std::make_shared<rclcpp::Node>(area_provider(), rclcpp::NodeOptions().context(context_));
      executor_->add_node(truth_node_);
      landmarks_ = truth_node_->create_publisher<uamc_interfaces::msg::LandmarkEvent>("/perception/landmarks", 10);
      signals_ = truth_node_->create_publisher<uamc_interfaces::msg::SignalObservation>("/perception/signals", 10);
      zones_ = truth_node_->create_publisher<uamc_interfaces::msg::ZoneObservation>("/perception/zones", 10);
      bays_ = truth_node_->create_publisher<uamc_interfaces::msg::BayObservation>("/perception/bays", 10);
      camera_ = node_->create_publisher<sensor_msgs::msg::Image>("/camera/image_raw", rclcpp::SensorDataQoS());
    }

    if (use_sim_clock()) {
      clock_ = node_->create_publisher<rosgraph_msgs::msg::Clock>("/clock", rclcpp::ClockQoS());
    }
    tf_ = node_->create_publisher<tf2_msgs::msg::TFMessage>("/tf", 10);
    route_ = node_->create_publisher<uamc_interfaces::msg::RouteProgress>("/localization/route_progress", 5);
    if (route_task()) {
      uamc_course::RouteSetup setup;
      setup.graph_file = std::string(UAMC_COURSE_DATA_DIR) + "/Competition_track_graph.graphml";
      setup.overlay_file = std::string(UAMC_COURSE_DATA_DIR) + "/practice_intermediate_section_overlay.yaml";
      setup.start_id = parking_task() ? "start_bays" : "start_route";
      setup.via = parking_task() ? std::vector<std::string>{} : std::vector<std::string>{"318", "333"};
      setup.to = parking_task() ? "226" : "227";
      setup.reference.min_radius_m = 0.411;
      setup.reference.spacing_m = 0.05;
      signal_route_ = uamc_course::build_course_route(setup);
      signal_state_ = node_->create_publisher<TaskState>("/mission/task_state", 10);
      request_source_ = "course_reference";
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
      basic_ = node_->create_publisher<TaskState>("/mission/task_state", 10);
    }
    status_sub_ = node_->create_subscription<Status>("/authority/status", 20,
      [this](const Status & message) {
        status_ = message;
        status_log_.push_back(message);
      });
    authorized_sub_ = node_->create_subscription<Authorized>("/drive/authorized", 20,
      [this](const Authorized & message) {
        authorized_log_.push_back(message);
      });

    if (!auto_setup_phase()) {
      return;
    }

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

  void publish_pose(double x, double y, double yaw, const rclcpp::Time & stamp)
  {
    tf2_msgs::msg::TFMessage message;
    geometry_msgs::msg::TransformStamped map_odom;
    map_odom.header.stamp = stamp;
    map_odom.header.frame_id = "map";
    map_odom.child_frame_id = "odom";
    map_odom.transform.rotation.w = 1.0;
    auto odom_car = map_odom;
    odom_car.header.frame_id = "odom";
    odom_car.child_frame_id = "base_link";
    odom_car.transform.translation.x = x;
    odom_car.transform.translation.y = y;
    odom_car.transform.rotation.z = std::sin(yaw / 2.0);
    odom_car.transform.rotation.w = std::cos(yaw / 2.0);
    message.transforms = {map_odom, odom_car};
    tf_->publish(message);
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
    if (parking_task() && publish_tf_) {publish_pose(pose_x_, pose_y_, pose_yaw_, now);}
    last_readiness_stamp_ = now;
    if (route_task()) {
      if (publish_camera_) {
        sensor_msgs::msg::Image image;
        if (!repeat_camera_stamp_ || uamc::stamp_ns(camera_stamp_) == 0) {camera_stamp_ = now;}
        image.header.stamp = camera_stamp_;
        image.header.frame_id = "camera";
        image.height = 1; image.width = 1; image.step = 1; image.encoding = "mono8"; image.data = {0};
        camera_->publish(image);
      }
      uamc_interfaces::msg::ZoneObservation zones;
      zones.header.stamp = now;
      zones.meta.valid = zone_valid_;
      zones.meta.source = area_provider() == "observation_node" ? zones.meta.SOURCE_FUSED : zones.meta.SOURCE_TRUTH;
      zones.meta.source_id = zone_source_id_;
      zones_->publish(zones);
      uamc_interfaces::msg::BayObservation bays;
      bays.header.stamp = now;
      bays.meta.valid = bay_valid_;
      bays.meta.source = bay_source_;
      bays.meta.source_id = bay_source_id_;
      bays_->publish(bays);
    }
    if (route_task() && signal_refresh_) {
      uamc_interfaces::msg::RouteProgress progress;
      progress.header.stamp = now;
      progress.header.frame_id = "map";
      progress.course_revision = "r2";
      progress.route_id = "route";
      progress.route_s_m = signal_s_m_;
      progress.status = progress.LOCALISED;
      const auto edge = signal_route_->path->edge_offset_of_s(signal_s_m_);
      progress.edge_id = std::to_string(edge->first);
      progress.s_m = edge->second;
      route_->publish(progress);
    }
    if (course_) {
      CourseFeatures camera;
      camera.header.stamp = now;
      camera.header.frame_id = "base_link";
      camera.valid = true;
      camera.finish_observed = finish_observed_;
      camera.finish_distance_m = 0.54;
      course_->publish(camera);
    }
    if (publish_lane_) {
      Lane lane;
      lane.path.header.stamp = now;
      lane.path.header.frame_id = "base_link";
      lane.valid = true;
      lane_->publish(lane);
    }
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
    if (signal_state_) {
      intent.speed_cap_mps = hold ? 0.0 : 0.12;
      if (uamc::stamp_ns(signal_epoch_) == 0) {signal_epoch_ = now;}
      TaskState task;
      task.header.stamp = now;
      task.header.frame_id = "base_link";
      task.identity = intent.identity;
      task.task_id = parking_task() ? "parking" : "signal_junction";
      task.handler = "signal";
      task.hold = hold;
      // A change of hold opens a new epoch.
      if (hold != last_signal_hold_) {
        last_signal_hold_ = hold;
        ++signal_epoch_count_;
        signal_epoch_ = now;
      }
      task.epoch = signal_epoch_count_;
      task.epoch_since = signal_epoch_;
      task.reverse_allowed = state_allows_reverse_;
      task.progress_m = signal_s_m_;
      task.finish_status = TaskState::FINISH_IN_BAND;
      task.sources.resize(1);
      task.sources[0].name = "course_reference";
      task.sources[0].source.stamp = now;
      signal_state_->publish(task);
    }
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
    request.source = request_source_;
    request.command.drive.speed = reverse_request_ ? -0.12 : request.command.drive.speed;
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
    if (last_basic_phase_ != basic_phase_ || last_basic_hold_ != intent.hold) {
      basic_epoch_ = intent.header.stamp;
      ++basic_epoch_count_;
      last_basic_phase_ = basic_phase_;
      last_basic_hold_ = intent.hold;
    }
    if (!freeze_basic_camera_) {basic_camera_stamp_ = intent.header.stamp;}
    if (!freeze_basic_scan_) {basic_scan_stamp_ = intent.header.stamp;}
    auto state = basic_task_state(
      intent.header.stamp, intent.identity, basic_phase_, intent.hold, 0.0, basic_epoch_count_,
      basic_epoch_, basic_camera_stamp_, basic_scan_stamp_);
    if (fixed_epoch_) {state.epoch = *fixed_epoch_;}
    state.reverse_allowed = state_allows_reverse_;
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
    if (operation == Control::Request::RESET) {
      auto r = std::make_shared<uamc_interfaces::srv::ResetAuthority::Request>();
      r->session_id = "test_session"; r->expected_revision = revision;
      return invoke<uamc_interfaces::srv::ResetAuthority>("/authority/reset", r);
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

  rclcpp::NodeOptions authority_options_;
  rclcpp::Publisher<tf2_msgs::msg::TFMessage>::SharedPtr tf_;
  bool publish_tf_{true};
  double pose_x_{10.29}, pose_y_{0.546}, pose_yaw_{3.141592653589793};
  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  rclcpp::Node::SharedPtr authority_;
  rclcpp::Node::SharedPtr truth_node_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr camera_;
  rclcpp::Publisher<uamc_interfaces::msg::LandmarkEvent>::SharedPtr landmarks_;
  rclcpp::Publisher<uamc_interfaces::msg::SignalObservation>::SharedPtr signals_;
  rclcpp::Publisher<uamc_interfaces::msg::ZoneObservation>::SharedPtr zones_;
  rclcpp::Publisher<uamc_interfaces::msg::BayObservation>::SharedPtr bays_;
  bool publish_camera_{true};
  bool repeat_camera_stamp_{false};
  builtin_interfaces::msg::Time camera_stamp_;
  bool zone_valid_{true};
  std::string zone_source_id_{"truth_observer"};
  bool bay_valid_{true};
  uint8_t bay_source_{uamc_interfaces::msg::ObservationMeta::SOURCE_TRUTH};
  std::string bay_source_id_{"truth_observer"};
  std::unique_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Publisher<rosgraph_msgs::msg::Clock>::SharedPtr clock_;
  rclcpp::Publisher<uamc_interfaces::msg::RouteProgress>::SharedPtr route_;
  rclcpp::Publisher<Lane>::SharedPtr lane_;
  rclcpp::Publisher<Scan>::SharedPtr scan_;
  rclcpp::Publisher<Backend>::SharedPtr backend_;
  rclcpp::Publisher<Motion>::SharedPtr motion_;
  rclcpp::Publisher<Recorder>::SharedPtr recorder_;
  rclcpp::Publisher<Intent>::SharedPtr intent_;
  rclcpp::Publisher<Request>::SharedPtr request_;
  rclcpp::Publisher<Assessment>::SharedPtr assessment_;
  rclcpp::Publisher<TaskState>::SharedPtr basic_;
  rclcpp::Publisher<TaskState>::SharedPtr signal_state_;
  std::optional<uamc_course::CourseRoute> signal_route_;
  builtin_interfaces::msg::Time signal_epoch_;
  bool signal_refresh_{false};
  bool last_signal_hold_{true};
  std::uint32_t signal_epoch_count_{1};
  double signal_s_m_{0.0};
  rclcpp::Publisher<CourseFeatures>::SharedPtr course_;
  rclcpp::Subscription<Status>::SharedPtr status_sub_;
  rclcpp::Subscription<Authorized>::SharedPtr authorized_sub_;
  Status status_;
  std::vector<Status> status_log_;
  std::vector<Authorized> authorized_log_;
  builtin_interfaces::msg::Time last_readiness_stamp_;
  builtin_interfaces::msg::Time basic_epoch_;
  std::uint32_t basic_epoch_count_{};
  builtin_interfaces::msg::Time basic_camera_stamp_;
  builtin_interfaces::msg::Time basic_scan_stamp_;
  bool freeze_basic_camera_{};
  // Test knobs: the reference source a request names, the epoch number the task state claims
  // whatever the phase did, and whether requests ask for reverse.
  std::string request_source_{"lane_tracker"};
  bool publish_lane_{true};
  std::optional<std::uint32_t> fixed_epoch_;
  bool reverse_request_{false};
  bool state_allows_reverse_{false};
  bool freeze_basic_scan_{};
  std::uint8_t basic_phase_{BasicState::STOP_INTERSECTION};
  std::uint8_t last_basic_phase_{BasicState::FAULT};
  bool last_basic_hold_{};
  bool finish_observed_{};
  std::string arm_;
};

class SignalAuthority : public TerminalContinuity
{
protected:
  bool signal_task() const override {return true;}
  bool auto_setup_phase() const override {return false;}

  void publish_route(uint8_t status, const std::string & edge = "1288")
  {
    uamc_interfaces::msg::RouteProgress progress;
    progress.header.stamp = node_->now();
    progress.header.frame_id = "map";
    progress.course_revision = "r2";
    progress.route_id = "route";
    progress.edge_id = edge;
    progress.status = status;
    route_->publish(progress);
    executor_->spin_some();
  }
};

class RouteReadiness : public SignalAuthority {};
class RouteOracleProvider : public SignalAuthority
{
protected:
  std::string signal_provider() const override {return "oracle";}
};
class RoutePlaceholderProvider : public SignalAuthority
{
protected:
  std::string signal_provider() const override {return "placeholder";}
};
class RoutePhysicalTruth : public SignalAuthority
{
protected:
  std::string session_environment() const override {return "Physical";}
};
class RouteSilentDetector : public SignalAuthority
{
protected:
  std::string signal_provider() const override {return "observation_node";}
};
class RouteMissingDescriptor : public SignalAuthority
{
protected:
  bool qualified_providers() const override {return false;}
};

TEST_F(RouteMissingDescriptor, MissingProviderDescriptorRefusesReadyAndArm)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  refresh();
  publish_route(Progress::UNINITIALISED);
  pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("Required capability camera_frames"), std::string::npos);
  EXPECT_FALSE(call(Control::Request::ARM, status_.revision).accepted);
}

TEST_F(RouteOracleProvider, OracleDoesNotQualify)
{
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("Required capability signal_state"), std::string::npos);
}

TEST_F(RoutePlaceholderProvider, PlaceholderDoesNotQualify)
{
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("Required capability signal_state"), std::string::npos);
}

TEST_F(RoutePhysicalTruth, TruthCannotQualifyInPhysicalEnvironment)
{
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("truth provider requires Simulation"), std::string::npos);
}

TEST_F(RouteSilentDetector, MatchingEndpointWithoutAnEnvelopeDoesNotQualify)
{
  signals_.reset();
  auto detector = std::make_shared<rclcpp::Node>("observation_node", rclcpp::NodeOptions().context(context_));
  executor_->add_node(detector);
  auto signals = detector->create_publisher<uamc_interfaces::msg::SignalObservation>("/perception/signals", 10);
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("signal_state"), std::string::npos);
  uamc_interfaces::msg::SignalObservation envelope;
  for (int invalid = 0; invalid < 3; ++invalid) {
    envelope.header.stamp = node_->now();
    envelope.meta.valid = invalid != 0;
    envelope.meta.source = invalid == 1 ? envelope.meta.SOURCE_TRUTH : envelope.meta.SOURCE_CAMERA;
    envelope.meta.source_id = invalid == 2 ? "wrong" : "observation_node";
    signals->publish(envelope);
    refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
    EXPECT_FALSE(status_.ready);
  }
  envelope.header.stamp = node_->now();
  envelope.meta.valid = true;
  envelope.meta.source = envelope.meta.SOURCE_CAMERA;
  envelope.meta.source_id = "observation_node";
  signals->publish(envelope);
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
}

TEST_F(RouteReadiness, InvalidZoneEnvelopeRefusesThenValidEnvelopeRestoresReady)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  zone_valid_ = false;
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("conflict_occupancy"), std::string::npos);
  zone_valid_ = true;
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
  EXPECT_FALSE(status_.armed);
}

TEST_F(RouteReadiness, WrongEnvelopeSourceDoesNotQualify)
{
  zone_source_id_ = "another_observer";
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("conflict_occupancy"), std::string::npos);
  zone_source_id_ = "truth_observer";
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
}

TEST_F(RouteReadiness, WrongOrDuplicateLandmarkPublisherRefusesReady)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  auto duplicate = node_->create_publisher<uamc_interfaces::msg::LandmarkEvent>("/perception/landmarks", 10);
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("route_landmarks"), std::string::npos);
}

TEST_F(RouteReadiness, MissingAndMalformedCameraRefuseThenFreshCameraQualifies)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  publish_camera_ = false;
  sensor_msgs::msg::Image image;
  image.header.stamp = node_->now(); image.header.frame_id = "camera";
  image.height = 1; image.width = 1; image.step = 1; image.encoding = "mono8";
  camera_->publish(image);
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("camera"), std::string::npos);
  publish_camera_ = true;
  publish_lane_ = false;
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
}

TEST_F(RouteReadiness, FutureImageCannotPoisonLaterHealthyFrames)
{
  publish_camera_ = false;
  sensor_msgs::msg::Image image;
  image.header.stamp = node_->now() + rclcpp::Duration::from_seconds(5.0);
  image.header.frame_id = "camera"; image.height = 1; image.width = 1;
  image.step = 1; image.encoding = "mono8"; image.data = {0};
  camera_->publish(image);
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  publish_camera_ = true;
  refresh(); publish_route(uamc_interfaces::msg::RouteProgress::UNINITIALISED); pump_for(70ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
}

TEST_F(SignalAuthority, UninitialisedFeedAllowsArmButNotStart)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  refresh();
  publish_route(Progress::UNINITIALISED);
  pump_for(70ms);
  ASSERT_TRUE(status_.ready) << status_.reason;
  const auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  EXPECT_FALSE(call(Control::Request::REGISTER).accepted);
  refresh();
  publish_route(Progress::LOCALISED);
  EXPECT_TRUE(call(Control::Request::REGISTER).accepted);
  EXPECT_FALSE(status_.permitted);
}

TEST_F(SignalAuthority, ARouteEdgeThatDoesNotMatchProgressCannotStart)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  refresh();
  publish_route(Progress::UNINITIALISED);
  pump_for(70ms);
  ASSERT_TRUE(status_.ready) << status_.reason;
  const auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  // Edge 1069 is on this route at the junction, but route_s=0 is at the start.
  refresh();
  publish_route(Progress::LOCALISED, "1069");
  EXPECT_FALSE(call(Control::Request::REGISTER).accepted);
}

// The parking task is the only one that may reverse, and only while its state allows it.
class ParkingAuthority : public SignalAuthority
{
protected:
  bool signal_task() const override {return false;}
  bool parking_task() const override {return true;}

  void start_run()
  {
    using Progress = uamc_interfaces::msg::RouteProgress;
    const auto first_edge = std::to_string(signal_route_->path->edge_offset_of_s(0.0)->first);
    refresh();
    publish_route(Progress::UNINITIALISED, first_edge);
    pump_for(70ms);
    ASSERT_TRUE(status_.ready) << status_.reason;
    const auto arm = call(Control::Request::ARM, status_.revision);
    ASSERT_TRUE(arm.accepted) << arm.reason;
    arm_ = arm.arm_id;
    publish_route(Progress::LOCALISED, first_edge);
    const auto registration = call(Control::Request::REGISTER);
    ASSERT_TRUE(registration.accepted) << registration.reason;
    signal_refresh_ = true;
    hold_for(80ms);
  }

  // Drives with the hold released for `duration` and the car measured at `speed`.
  void drive_for(Clock::duration duration, double speed = 0.0)
  {
    const auto end = Clock::now() + duration;
    do {
      refresh(Assessment::CLEAR, false);
      feedback(speed);
      pump_for(8ms);
    } while (Clock::now() < end);
  }

  double lowest_authorized_speed() const
  {
    double lowest = 0.0;
    for (const auto & drive : authorized_log_) {
      lowest = std::min(lowest, static_cast<double>(drive.command.drive.speed));
    }
    return lowest;
  }
};

class RouteBayReadiness : public ParkingAuthority {};

TEST_F(RouteBayReadiness, BayEnvelopeRequiresMatchingValidTruthAndCanRecover)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  const auto edge = std::to_string(signal_route_->path->edge_offset_of_s(0.0)->first);
  for (int invalid = 0; invalid < 3; ++invalid) {
    bay_valid_ = invalid != 0;
    bay_source_ = invalid == 1 ? uamc_interfaces::msg::ObservationMeta::SOURCE_CAMERA :
      uamc_interfaces::msg::ObservationMeta::SOURCE_TRUTH;
    bay_source_id_ = invalid == 2 ? "wrong" : "truth_observer";
    refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(60ms);
    EXPECT_FALSE(status_.ready);
    EXPECT_NE(status_.reason.find("bay_occupancy"), std::string::npos);
  }
  bay_valid_ = true;
  bay_source_ = uamc_interfaces::msg::ObservationMeta::SOURCE_TRUTH;
  bay_source_id_ = "truth_observer";
  refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(60ms);
  EXPECT_TRUE(status_.ready) << status_.reason;
}

class RouteLidarBayReadiness : public ParkingAuthority
{
protected:
  std::string area_provider() const override {return "observation_node";}
};

TEST_F(RouteLidarBayReadiness, ReadyAndArmNeedLidarEnvelopeButNotAFreeBay)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  const auto edge = std::to_string(signal_route_->path->edge_offset_of_s(0.0)->first);
  bay_source_id_ = "observation_node";
  refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(60ms);
  EXPECT_FALSE(status_.ready);
  bay_source_ = uamc_interfaces::msg::ObservationMeta::SOURCE_LIDAR;
  refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(60ms);
  ASSERT_TRUE(status_.ready) << status_.reason;
  const auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  refresh(); feedback(0.0); publish_route(Progress::ACQUIRING, edge);
  const auto refused = call(Control::Request::REGISTER);
  EXPECT_FALSE(refused.accepted);
  EXPECT_NE(refused.reason.find("local"), std::string::npos) << refused.reason;
  refresh(); feedback(0.0); publish_route(Progress::LOCALISED, edge);
  const auto accepted = call(Control::Request::REGISTER);
  EXPECT_TRUE(accepted.accepted) << accepted.reason;
}

class RouteFusedZoneReadiness : public SignalAuthority
{
protected:
  std::string area_provider() const override {return "observation_node";}
  std::string signal_provider() const override {return "observation_node";}
};

TEST_F(RouteFusedZoneReadiness, EmptyCameraAndFusedEnvelopesQualifyButDuplicateDoesNot)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  zone_source_id_ = "observation_node";
  uamc_interfaces::msg::SignalObservation signal;
  signal.meta.valid = true;
  signal.meta.source = signal.meta.SOURCE_CAMERA;
  signal.meta.source_id = "observation_node";
  signal.header.stamp = node_->now();
  signals_->publish(signal);
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  ASSERT_TRUE(status_.ready) << status_.reason;
  auto duplicate = node_->create_publisher<uamc_interfaces::msg::ZoneObservation>("/perception/zones", 10);
  refresh(); publish_route(Progress::UNINITIALISED); pump_for(70ms);
  EXPECT_FALSE(status_.ready);
  EXPECT_NE(status_.reason.find("conflict_occupancy"), std::string::npos);
}

class RouteRunDeadline : public ParkingAuthority
{
protected:
  double run_deadline_s() const override {return 1.0;}
};

TEST_F(RouteRunDeadline, InvalidDurationIsRejectedByConstruction)
{
  for (const double value : {-1.0, 3600.01, std::numeric_limits<double>::infinity(),
      std::numeric_limits<double>::quiet_NaN()}) {
    auto options = authority_options_;
    options.append_parameter_override("run_deadline_s", value);
    EXPECT_THROW(uamc::make_motion_authority(options), std::invalid_argument);
  }
}

TEST_F(RouteRunDeadline, CompletionBeforeDeadlineUsesTheNormalFinishGate)
{
  start_run();
  hold_for(500ms);
  const auto reply = call(Control::Request::COMPLETE, status_.revision);
  ASSERT_TRUE(reply.accepted) << reply.reason;
  pump_for(30ms);
  EXPECT_EQ(status_.revoked_outcome, Outcome::COMPLETED);
}

TEST_F(RouteRunDeadline, OperatorStopBeforeDeadlineRemainsCancelled)
{
  start_run();
  ASSERT_TRUE(call(Control::Request::STOP).accepted);
  pump_for(50ms);
  EXPECT_EQ(status_.revoked_outcome, Outcome::CANCELLED);
  EXPECT_EQ(status_.revoked_reason, "Operator Stop");
}

TEST_F(RouteRunDeadline, WaitingArmedDoesNotSpendTheRunBudget)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  const auto edge = std::to_string(signal_route_->path->edge_offset_of_s(0.0)->first);
  refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(70ms);
  const auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  const auto end = Clock::now() + 1200ms;
  do {refresh(); feedback(0.0); publish_route(Progress::UNINITIALISED, edge); pump_for(8ms);} while (Clock::now() < end);
  EXPECT_TRUE(status_.armed) << status_.reason << ": " << status_.revoked_reason;
  refresh(); publish_route(Progress::LOCALISED, edge);
  ASSERT_TRUE(call(Control::Request::REGISTER).accepted);
  signal_refresh_ = true;
  hold_for(300ms);
  EXPECT_TRUE(status_.armed);
}

TEST_F(RouteRunDeadline, DeadlineFaultsEvenWhileHealthyRouteIsHeld)
{
  start_run();
  hold_for(1300ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_run_id, "test_run");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Run deadline expired");
}

TEST_F(RouteRunDeadline, ReservationTimeIsNotRenewedOnActivation)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  const auto edge = std::to_string(signal_route_->path->edge_offset_of_s(0.0)->first);
  refresh(); publish_route(Progress::UNINITIALISED, edge); pump_for(70ms);
  auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  refresh(); publish_route(Progress::LOCALISED, edge);
  ASSERT_TRUE(call(Control::Request::REGISTER).accepted);
  const auto saved_arm = std::exchange(arm_, "");
  signal_refresh_ = true;
  const auto end = Clock::now() + 300ms;
  do {refresh(); feedback(0.0); pump_for(8ms);} while (Clock::now() < end);
  arm_ = saved_arm;
  hold_for(800ms);
  EXPECT_EQ(status_.revoked_run_id, "test_run");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Run deadline expired");
  EXPECT_FALSE(status_.permitted);
}

TEST_F(RouteRunDeadline, LateCompleteCannotOverwriteExpiryAndResetGetsFreshBudget)
{
  start_run();
  hold_for(1200ms);
  ASSERT_EQ(status_.revoked_reason, "Run deadline expired");
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
  hold_for(60ms);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Run deadline expired");
  ASSERT_TRUE(call(Control::Request::RESET, status_.revision).accepted);
  arm_.clear();
  refresh(); pump_for(40ms);
  auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  refresh();
  ASSERT_TRUE(call(Control::Request::REGISTER).accepted);
  hold_for(400ms);
  EXPECT_TRUE(status_.armed) << status_.reason;
  hold_for(800ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_reason, "Run deadline expired");
}

class RouteCameraContinuity : public ParkingAuthority {};

TEST_F(RouteCameraContinuity, FrozenCameraFaultsTheRunAndFreshImagesDoNotResumeIt)
{
  start_run();
  ASSERT_FALSE(arm_.empty());
  drive_for(300ms);
  ASSERT_TRUE(status_.armed);
  ASSERT_TRUE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const auto & drive) {return std::abs(drive.command.drive.speed) > 0.001;}));
  publish_camera_ = false;
  drive_for(900ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_run_id, "test_run");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_NE(status_.revoked_reason.find("camera"), std::string::npos);
  publish_camera_ = true;
  drive_for(200ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
}

TEST_F(RouteCameraContinuity, RepeatedImageStampCannotRenewTheCamera)
{
  start_run();
  drive_for(300ms);
  repeat_camera_stamp_ = true;
  drive_for(900ms);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_run_id, "test_run");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_NE(status_.revoked_reason.find("camera"), std::string::npos);
}

// B8a: a route task that declares the lane. A lane request is used while the lane is current; with
// the lane gone the course reference keeps the run armed.
class LaneSignalAuthority : public ParkingAuthority
{
protected:
  bool signal_task() const override {return true;}
  bool parking_task() const override {return false;}
};

TEST_F(LaneSignalAuthority, TheLaneIsUsedWhileCurrentAndTheCourseReferenceCarriesTheRunWithout)
{
  start_run();
  request_source_ = "lane_tracker";
  authorized_log_.clear();
  drive_for(150ms, 0.05);
  EXPECT_TRUE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const Authorized & drive) {return drive.command.drive.speed > 0.0;}));

  // The lane goes (longer than the fixture's 0.15 s sensor timeout) and the mission falls back to
  // the course reference, as it does when the lane is stale: the run stays armed and moves.
  publish_lane_ = false;
  request_source_ = "course_reference";
  drive_for(250ms, 0.05);
  authorized_log_.clear();
  drive_for(150ms, 0.05);
  EXPECT_TRUE(status_.armed) << status_.reason;
  EXPECT_TRUE(std::any_of(authorized_log_.begin(), authorized_log_.end(),
    [](const Authorized & drive) {return drive.command.drive.speed > 0.0;}));
}

TEST_F(ParkingAuthority, ZeroDeadlineLeavesAHealthyRunAlive)
{
  start_run();
  hold_for(1200ms);
  EXPECT_TRUE(status_.armed) << status_.reason;
}

TEST_F(ParkingAuthority, ARearRequestIsRefusedWhenTheStateDoesNotAllowReverse)
{
  start_run();
  reverse_request_ = true;
  drive_for(400ms);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(lowest_authorized_speed(), 0.0);
}

TEST_F(ParkingAuthority, ReversesOnlyAtStandstillByMagnitudeAndStopsBeforeGoingForward)
{
  start_run();
  state_allows_reverse_ = true;
  reverse_request_ = true;
  // The car is still measured moving: the reverse waits for standstill.
  drive_for(100ms, 0.1);
  EXPECT_EQ(lowest_authorized_speed(), 0.0);
  EXPECT_FALSE(status_.permitted);
  // At standstill it reverses, within the stated magnitude.
  drive_for(250ms);
  EXPECT_TRUE(status_.permitted) << status_.reason;
  EXPECT_LT(lowest_authorized_speed(), 0.0);
  EXPECT_GE(lowest_authorized_speed(), -0.12);
  // A forward request while backing is brought through zero before it may go forward.
  reverse_request_ = false;
  authorized_log_.clear();
  drive_for(150ms);
  bool saw_zero = false;
  for (const auto & drive : authorized_log_) {
    saw_zero = saw_zero || drive.command.drive.speed == 0.0;
    if (!saw_zero) {EXPECT_LE(drive.command.drive.speed, 0.0);}
  }
  EXPECT_TRUE(saw_zero);
}


TEST_F(ParkingAuthority, ABayFinishInTheRightBayCompletes)
{
  start_run();
  hold_for(500ms);
  const auto complete = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(complete.accepted) << complete.reason;
}
TEST_F(ParkingAuthority, ABayFinishInAnotherBayIsRefused)
{
  start_run(); pose_x_ = 11.075; hold_for(500ms);
  const auto complete = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_FALSE(complete.accepted);
  EXPECT_NE(complete.reason.find("bay pose"), std::string::npos) << complete.reason;
}
TEST_F(ParkingAuthority, ABayFinishOutOfTheLinesIsRefused)
{
  start_run(); pose_y_ += 0.05; hold_for(500ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
}
TEST_F(ParkingAuthority, ABayFinishTurnedTooFarIsRefused)
{
  start_run(); pose_yaw_ += 0.15; hold_for(500ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
}
TEST_F(ParkingAuthority, ABayFinishOnAStalePoseIsRefused)
{
  start_run(); hold_for(500ms); publish_tf_ = false; hold_for(310ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
}
TEST_F(ParkingAuthority, ABayFinishWithABrokenDwellIsRefused)
{
  start_run(); hold_for(500ms); feedback(0.1); hold_for(70ms);
  EXPECT_FALSE(call(Control::Request::COMPLETE, status_.revision).accepted);
}
TEST_F(ParkingAuthority, AParkingTaskWithoutItsBayDoesNotStart)
{
  for (const auto & id : {std::string(""), std::string("bay_xx")}) {
    auto options = authority_options_;
    auto params = options.parameter_overrides();
    for (auto & param : params) {
      if (param.get_name() == "parking_bay") {param = rclcpp::Parameter("parking_bay", id);}
    }
    options.parameter_overrides(params);
    EXPECT_THROW(uamc::make_motion_authority(options), std::invalid_argument);
  }
}

TEST_F(SignalAuthority, CurrentRouteRenewalsPreserveFinishDwell)
{
  using Progress = uamc_interfaces::msg::RouteProgress;
  refresh();
  publish_route(Progress::UNINITIALISED);
  pump_for(70ms);
  ASSERT_TRUE(status_.ready) << status_.reason;
  const auto arm = call(Control::Request::ARM, status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  arm_ = arm.arm_id;
  publish_route(Progress::LOCALISED);
  ASSERT_TRUE(call(Control::Request::REGISTER).accepted);
  signal_s_m_ = signal_route_->path->length() - 0.1;
  signal_refresh_ = true;
  hold_for(500ms);
  const auto complete = call(Control::Request::COMPLETE, status_.revision);
  EXPECT_TRUE(complete.accepted) << complete.reason;
}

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

TEST_F(BasicTerminalContinuity, RevisitingAnEarlierPhaseInALaterEpochIsAccepted)
{
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;
  const auto first_epoch = basic_epoch_count_;

  // A retry or a roundabout re-yield goes back to an earlier phase. The old phase order
  // rejected this; epoch order accepts it because the epoch rose.
  basic_phase_ = BasicState::APPROACH_CROSSWALK;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_GT(basic_epoch_count_, first_epoch);
  EXPECT_TRUE(status_.permitted) << status_.reason;
  EXPECT_TRUE(status_.armed) << status_.revoked_reason;
}

TEST_F(BasicTerminalContinuity, AnEpochThatGoesDownIsRejected)
{
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;

  fixed_epoch_ = basic_epoch_count_ - 1;
  basic_phase_ = BasicState::APPROACH_CROSSWALK;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
  }
  EXPECT_FALSE(status_.permitted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason,
    "Waiting for matching current Basic state, intent and observations");
}

TEST_F(BasicTerminalContinuity, APhaseChangeWithinTheSameEpochIsRejected)
{
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;

  fixed_epoch_ = basic_epoch_count_;
  basic_phase_ = BasicState::VERIFY_LANE_RETURN;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
  }
  EXPECT_FALSE(status_.permitted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
}

TEST_F(BasicTerminalContinuity, ARequestFromAnUndeclaredReferenceSourceCannotDrive)
{
  basic_phase_ = BasicState::BYPASS;
  request_source_ = "course_reference";
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
    EXPECT_FALSE(status_.permitted);
  }
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
}

TEST_F(BasicTerminalContinuity, ReverseIsRefusedWhenTheTaskStateDoesNotAllowIt)
{
  basic_phase_ = BasicState::BYPASS;
  refresh(Assessment::CLEAR, false);
  wait_for_next_status();
  ASSERT_TRUE(status_.permitted) << status_.reason;

  reverse_request_ = true;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
  }
  EXPECT_FALSE(status_.permitted);
  for (const auto & drive : authorized_log_) {
    EXPECT_GE(drive.command.drive.speed, 0.0);
  }
}

TEST_F(BasicTerminalContinuity, ReverseAllowedByTheStateIsStillNotAuthorizedWithoutARearArc)
{
  // Definition and state both say yes only in a later task; Basic never reverses. Even if a
  // state claimed it, the task definition forbids it, so the request cannot drive.
  basic_phase_ = BasicState::BYPASS;
  state_allows_reverse_ = true;
  reverse_request_ = true;
  const auto end = Clock::now() + 500ms;
  while (Clock::now() < end && status_.armed) {
    refresh(Assessment::CLEAR, false);
    feedback(0.0);
    pump_for(8ms);
    EXPECT_FALSE(status_.permitted);
  }
  for (const auto & drive : authorized_log_) {
    EXPECT_GE(drive.command.drive.speed, 0.0);
  }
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
  init.set_domain_id(test_domain_id(77));
  context->init(0, nullptr, init);
  auto options = rclcpp::NodeOptions().context(context).parameter_overrides(
    {{"session_id", "typed_session"}, {"max_steering", 0.5}, {"footprint_front", 0.30}});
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

namespace
{
class RunPhaseStateMachine : public TerminalContinuity
{
protected:
  bool auto_setup_phase() const override {return false;}
  double standstill_dwell() const override {return 0.12;}
  double command_timeout() const override {return 0.15;}
  double sensor_timeout() const override {return 0.12;}

  void publish_readiness(
    bool publish_lane = true, bool publish_scan = true,
    bool backend_ready = true, bool recorder_ready = true,
    bool publish_starting = true, double speed = 0.0,
    bool publish_backend = true, bool publish_recorder = true,
    uint8_t starting_coverage = Assessment::CLEAR)
  {
    const auto now = node_->now();
    last_readiness_stamp_ = now;
    if (route_task() && signal_refresh_) {
      uamc_interfaces::msg::RouteProgress progress;
      progress.header.stamp = now;
      progress.header.frame_id = "map";
      progress.course_revision = "r2";
      progress.route_id = "route";
      progress.route_s_m = signal_s_m_;
      progress.status = progress.LOCALISED;
      const auto edge = signal_route_->path->edge_offset_of_s(signal_s_m_);
      progress.edge_id = std::to_string(edge->first);
      progress.s_m = edge->second;
      route_->publish(progress);
    }
    if (course_) {
      CourseFeatures camera;
      camera.header.stamp = now;
      camera.header.frame_id = "base_link";
      camera.valid = true;
      camera.finish_observed = finish_observed_;
      camera.finish_distance_m = 0.54;
      course_->publish(camera);
    }
    if (publish_lane) {
      Lane lane;
      lane.path.header.stamp = now;
      lane.path.header.frame_id = "base_link";
      lane.valid = true;
      lane_->publish(lane);
    }
    if (publish_scan) {
      Scan scan;
      scan.header.stamp = now;
      scan.ranges = {1.0};
      scan_->publish(scan);
    }
    if (publish_backend) {
      backend_status(backend_ready);
    }
    if (publish_recorder) {
      recorder_status(recorder_ready);
    }
    executor_->spin_some();

    if (publish_starting) {
      Assessment assessment;
      assessment.header.stamp = now;
      assessment.header.frame_id = "base_link";
      assessment.identity.session_id = "test_session";
      assessment.coverage = starting_coverage;
      assessment.horizon_m = 0.8;
      assessment_->publish(assessment);
    }
    feedback(speed);
  }

  void wait_until_ready()
  {
    const auto deadline = Clock::now() + 2s;
    while (!status_.ready && Clock::now() < deadline) {
      publish_readiness();
      pump_for(10ms);
    }
    ASSERT_TRUE(status_.ready) << status_.reason;
  }

  void publish_run_step(
    const std::string & arm_id, const std::string & run_id,
    bool hold, double speed_cap, double steering,
    uint8_t coverage, double contact_travel_m = 0.20,
    double nearest_separation_m = 0.20, bool publish_request_and_assessment = true,
    double horizon_m = 0.8)
  {
    const auto now = node_->now();
    Intent intent;
    intent.header.stamp = now;
    intent.identity.session_id = "test_session";
    intent.identity.arm_id = arm_id;
    intent.identity.run_id = run_id;
    intent.hold = hold;
    intent.speed_cap_mps = speed_cap;
    if (basic_) {
      if (last_basic_phase_ != basic_phase_ || last_basic_hold_ != hold) {
        basic_epoch_ = intent.header.stamp;
        ++basic_epoch_count_;
        last_basic_phase_ = basic_phase_;
        last_basic_hold_ = hold;
      }
      basic_->publish(basic_task_state(
        intent.header.stamp, intent.identity, basic_phase_, hold, basic_progress_,
        basic_epoch_count_, basic_epoch_, last_readiness_stamp_, last_readiness_stamp_));
    }
    intent_->publish(intent);
    if (!publish_request_and_assessment) {
      executor_->spin_some();
      return;
    }

    Request request;
    request.command.header.stamp = now;
    request.command.header.frame_id = "base_link";
    request.command.drive.speed = speed_cap;
    request.command.drive.steering_angle = steering;
    request.identity = intent.identity;
    request.lane_source.stamp = last_readiness_stamp_;
    request.source = "lane_tracker";
    request_->publish(request);
    executor_->spin_some();

    Assessment assessment;
    assessment.header.stamp = last_readiness_stamp_;
    assessment.header.frame_id = "base_link";
    assessment.identity = intent.identity;
    assessment.request_source.stamp = now;
    assessment.lane_source.stamp = last_readiness_stamp_;
    assessment.steering_rad = request.command.drive.steering_angle;
    assessment.coverage = coverage;
    assessment.contact_travel_m = contact_travel_m;
    assessment.nearest_separation_m = nearest_separation_m;
    assessment.horizon_m = horizon_m;
    assessment_->publish(assessment);
    executor_->spin_some();
  }

  Control::Response arm_cmd(uint64_t expected_revision)
  {
    auto r = std::make_shared<uamc_interfaces::srv::ArmAuthority::Request>();
    r->session_id = "test_session";
    r->expected_revision = expected_revision;
    return invoke<uamc_interfaces::srv::ArmAuthority>("/authority/arm", r);
  }

  Control::Response reset_cmd(uint64_t expected_revision)
  {
    auto r = std::make_shared<uamc_interfaces::srv::ResetAuthority::Request>();
    r->session_id = "test_session";
    r->expected_revision = expected_revision;
    return invoke<uamc_interfaces::srv::ResetAuthority>("/authority/reset", r);
  }

  Control::Response stop_cmd()
  {
    auto r = std::make_shared<uamc_interfaces::srv::StopAuthority::Request>();
    r->session_id = "test_session";
    return invoke<uamc_interfaces::srv::StopAuthority>("/authority/stop", r);
  }

  Control::Response register_cmd(const std::string & arm_id, const std::string & run_id)
  {
    auto r = std::make_shared<uamc_interfaces::srv::RegisterRun::Request>();
    r->identity.session_id = "test_session";
    r->identity.arm_id = arm_id;
    r->identity.run_id = run_id;
    return invoke<uamc_interfaces::srv::RegisterRun>("/authority/register_run", r);
  }

  Control::Response cancel_cmd(const std::string & arm_id, const std::string & run_id)
  {
    auto r = std::make_shared<uamc_interfaces::srv::CancelRun::Request>();
    r->identity.session_id = "test_session";
    r->identity.arm_id = arm_id;
    r->identity.run_id = run_id;
    return invoke<uamc_interfaces::srv::CancelRun>("/authority/cancel_run", r);
  }

  Control::Response complete_cmd(
    const std::string & arm_id, const std::string & run_id, uint64_t expected_revision)
  {
    auto r = std::make_shared<uamc_interfaces::srv::CompleteRun::Request>();
    r->identity.session_id = "test_session";
    r->identity.arm_id = arm_id;
    r->identity.run_id = run_id;
    r->expected_revision = expected_revision;
    r->reason = "Fixture terminal completion";
    return invoke<uamc_interfaces::srv::CompleteRun>("/authority/complete_run", r);
  }

  Control::Response fault_cmd(
    const std::string & arm_id, const std::string & run_id, const std::string & reason)
  {
    auto r = std::make_shared<uamc_interfaces::srv::FaultRun::Request>();
    r->identity.session_id = "test_session";
    r->identity.arm_id = arm_id;
    r->identity.run_id = run_id;
    r->reason = reason;
    return invoke<uamc_interfaces::srv::FaultRun>("/authority/fault_run", r);
  }

  double basic_progress_{0.0};
};

class BasicRunPhaseStateMachine : public RunPhaseStateMachine
{
protected:
  bool basic_task() const override {return true;}
};

class CommissioningAuthority : public RunPhaseStateMachine
{
protected:
  bool allow_unobserved_stopping_corridor() const override {return true;}
};

TEST_F(CommissioningAuthority, AcceptsUnknownCoverageButKeepsObstacleAndInvalidScanVetoes)
{
  const auto refresh = [this]() {
    publish_readiness(true, true, true, true, true, 0.0, true, true, Assessment::UNKNOWN);
  };
  for (int i = 0; i < 20 && !status_.ready; ++i) {
    refresh();
    wait_for_next_status();
  }
  ASSERT_TRUE(status_.ready);
  const auto arm = arm_cmd(status_.revision);
  ASSERT_TRUE(arm.accepted);
  ASSERT_TRUE(register_cmd(arm.arm_id, "commissioning").accepted);
  for (int i = 0; i < 5 && !status_.permitted; ++i) {
    refresh();
    publish_run_step(arm.arm_id, "commissioning", false, 0.16, 0.0, Assessment::UNKNOWN);
    wait_for_next_status();
  }
  ASSERT_TRUE(status_.permitted);
  EXPECT_GT(authorized_log_.back().command.drive.speed, 0.0);

  refresh();
  publish_run_step(arm.arm_id, "commissioning", false, 0.16, 0.0, Assessment::OCCUPIED, 0.02);
  wait_for_next_status();
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.reason, "Obstacle veto in stopping envelope");
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);

  refresh();
  publish_run_step(
    arm.arm_id, "commissioning", false, 0.16, 0.0, Assessment::UNKNOWN, 0.0, 0.0, true, 0.0);
  wait_for_next_status();
  EXPECT_FALSE(status_.permitted);
  EXPECT_TRUE(status_.faulted);
}

TEST_F(RunPhaseStateMachine, StopDuringRegistrationRevokesAndRejectsSubsequentIntent)
{
  wait_until_ready();
  const auto arm = arm_cmd(status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  const auto reg = register_cmd(arm.arm_id, "run_reserved_stop");
  ASSERT_TRUE(reg.accepted) << reg.reason;
  const uint64_t reserved_revision = reg.revision;
  wait_for_next_status();
  EXPECT_TRUE(status_.armed);
  EXPECT_EQ(status_.identity.arm_id, arm.arm_id);
  EXPECT_TRUE(status_.identity.run_id.empty());

  const size_t auth_before = authorized_log_.size();
  const auto stop = stop_cmd();
  executor_->spin_some();
  ASSERT_TRUE(stop.accepted) << stop.reason;
  EXPECT_EQ(stop.revision, reserved_revision + 1);
  EXPECT_TRUE(stop.arm_id.empty());

  ASSERT_GT(authorized_log_.size(), auth_before);
  const auto & neutral = authorized_log_.back();
  EXPECT_DOUBLE_EQ(neutral.command.drive.speed, 0.0);
  EXPECT_DOUBLE_EQ(neutral.command.drive.steering_angle, 0.0);
  EXPECT_TRUE(neutral.identity.arm_id.empty());
  EXPECT_TRUE(neutral.identity.run_id.empty());

  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.faulted);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_run_id, "run_reserved_stop");
  EXPECT_EQ(status_.revoked_outcome, Outcome::CANCELLED);
  EXPECT_EQ(status_.revoked_reason, "Operator Stop");

  publish_readiness();
  publish_run_step(arm.arm_id, "run_reserved_stop", false, 0.2, 0.1, Assessment::CLEAR);
  wait_for_next_status();
  EXPECT_FALSE(status_.armed);
  EXPECT_TRUE(status_.identity.run_id.empty());
  EXPECT_FALSE(status_.permitted);
}

TEST_F(RunPhaseStateMachine, ReservationExpiryRevokesOncePublishesNeutralAndIgnoresLateIntent)
{
  wait_until_ready();
  const auto arm = arm_cmd(status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  const auto reg = register_cmd(arm.arm_id, "run_reserved_expire");
  ASSERT_TRUE(reg.accepted) << reg.reason;
  const uint64_t reserved_revision = reg.revision;

  const auto deadline = Clock::now() + 450ms;
  while (status_.armed && Clock::now() < deadline) {
    publish_readiness();
    pump_for(12ms);
  }

  ASSERT_FALSE(status_.armed);
  EXPECT_FALSE(status_.faulted);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revision, reserved_revision + 1);
  EXPECT_EQ(status_.revoked_run_id, "run_reserved_expire");
  EXPECT_EQ(status_.revoked_outcome, Outcome::CANCELLED);
  EXPECT_EQ(status_.revoked_reason, "Start reservation expired without mission intent");

  ASSERT_FALSE(authorized_log_.empty());
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);

  // Late intent for the expired reservation must be ignored.
  publish_readiness();
  publish_run_step(arm.arm_id, "run_reserved_expire", false, 0.2, 0.1, Assessment::CLEAR);
  wait_for_next_status();
  EXPECT_FALSE(status_.armed);
  EXPECT_TRUE(status_.identity.run_id.empty());
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revision, reserved_revision + 1);
}

TEST_F(RunPhaseStateMachine, ReadinessBlocksControlAndFaultsArmedReservedAndActivePhases)
{
  // Disarmed without inputs -> ready == false, Arm rejected.
  wait_for_next_status();
  EXPECT_FALSE(status_.ready);
  EXPECT_FALSE(arm_cmd(status_.revision).accepted);

  // Restoring inputs allows Arm.
  wait_until_ready();
  const auto arm_check = arm_cmd(status_.revision);
  ASSERT_TRUE(arm_check.accepted) << arm_check.reason;
  // Readiness loss blocks Register before the next tick also faults Armed.
  backend_status(false);
  executor_->spin_some();
  EXPECT_FALSE(register_cmd(arm_check.arm_id, "run_blocked_reg").accepted);
  wait_for_next_status();
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_FALSE(status_.armed);
  EXPECT_TRUE(status_.revoked_run_id.empty());

  // Cannot Reset while inputs are still missing.
  EXPECT_FALSE(reset_cmd(status_.revision).accepted);
  wait_until_ready();
  EXPECT_TRUE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  ASSERT_TRUE(reset_cmd(status_.revision).accepted);

  // Backend readiness loss faults Armed phase without recording a revoked run.
  const auto arm1 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm1.accepted) << arm1.reason;
  publish_readiness(true, true, false, true);
  wait_for_next_status();
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_FALSE(status_.armed);
  EXPECT_TRUE(status_.revoked_run_id.empty());

  wait_until_ready();
  ASSERT_TRUE(reset_cmd(status_.revision).accepted);

  // Sensor staleness faults Reserved phase and records revoked run.
  const auto arm2 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm2.accepted) << arm2.reason;
  const auto reg2 = register_cmd(arm2.arm_id, "run_ready_reserved");
  ASSERT_TRUE(reg2.accepted) << reg2.reason;
  const auto wait_stale_reserved = Clock::now() + 450ms;
  while (status_.armed && Clock::now() < wait_stale_reserved) {
    publish_readiness(false, true, true, true);
    pump_for(15ms);
  }
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_run_id, "run_ready_reserved");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);

  wait_until_ready();
  EXPECT_TRUE(status_.ready);
  ASSERT_TRUE(reset_cmd(status_.revision).accepted);

  // Recorder readiness loss faults Active phase; restoring inputs restores ready == true.
  const auto arm3 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm3.accepted) << arm3.reason;
  const auto reg3 = register_cmd(arm3.arm_id, "run_ready_active");
  ASSERT_TRUE(reg3.accepted) << reg3.reason;
  for (int i = 0; i < 6 && !status_.permitted; ++i) {
    publish_readiness();
    publish_run_step(arm3.arm_id, "run_ready_active", false, 0.2, 0.0, Assessment::CLEAR);
    wait_for_next_status();
  }
  ASSERT_EQ(status_.identity.run_id, "run_ready_active");
  ASSERT_TRUE(status_.permitted) << status_.reason;

  publish_readiness(true, true, true, false);
  wait_for_next_status();
  EXPECT_FALSE(status_.ready);
  EXPECT_TRUE(status_.faulted);
  EXPECT_FALSE(status_.armed);
  EXPECT_FALSE(status_.permitted);
  EXPECT_EQ(status_.revoked_run_id, "run_ready_active");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);

  wait_until_ready();
  EXPECT_TRUE(status_.ready);
  EXPECT_TRUE(status_.faulted);
}

TEST_F(RunPhaseStateMachine, ResetPreconditionsAndStopWhileFaulted)
{
  wait_until_ready();
  // Reset rejected in Disarmed.
  EXPECT_FALSE(reset_cmd(status_.revision).accepted);

  // Enter Active, then fault.
  const auto arm1 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm1.accepted);
  ASSERT_TRUE(register_cmd(arm1.arm_id, "run_to_reset").accepted);
  publish_readiness();
  publish_run_step(arm1.arm_id, "run_to_reset", true, 0.0, 0.0, Assessment::OCCUPIED);
  wait_for_next_status();
  ASSERT_TRUE(fault_cmd(arm1.arm_id, "run_to_reset", "Injected fault").accepted);
  wait_for_next_status();
  ASSERT_TRUE(status_.faulted);
  EXPECT_EQ(status_.reason, "Injected fault");

  // Stop while Faulted keeps faulted == true and fault_reason while incrementing revision and publishing neutral.
  const uint64_t fault_rev = status_.revision;
  const size_t auth_before_stop = authorized_log_.size();
  const auto stop_in_fault = stop_cmd();
  executor_->spin_some();
  ASSERT_TRUE(stop_in_fault.accepted);
  EXPECT_EQ(stop_in_fault.revision, fault_rev + 1);
  EXPECT_TRUE(status_.faulted);
  EXPECT_EQ(status_.reason, "Injected fault");
  ASSERT_GT(authorized_log_.size(), auth_before_stop);
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);

  // Wrong revision rejected.
  EXPECT_FALSE(reset_cmd(fault_rev).accepted);
  // Non-zero motion rejected.
  publish_readiness(true, true, true, true, true, 0.10);
  wait_for_next_status();
  EXPECT_FALSE(reset_cmd(status_.revision).accepted);
  // Missing readiness rejected.
  publish_readiness(true, true, false, true, true, 0.0);
  wait_for_next_status();
  EXPECT_FALSE(reset_cmd(status_.revision).accepted);

  // Ready + standstill + current revision succeeds, preserves retained result, and allows fresh run.
  wait_until_ready();
  const uint64_t pre_reset_rev = status_.revision;
  const auto reset = reset_cmd(pre_reset_rev);
  ASSERT_TRUE(reset.accepted) << reset.reason;
  EXPECT_EQ(reset.revision, pre_reset_rev + 1);
  wait_for_next_status();
  EXPECT_FALSE(status_.faulted);
  EXPECT_FALSE(status_.armed);
  EXPECT_EQ(status_.revoked_run_id, "run_to_reset");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Injected fault");

  const auto arm2 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm2.accepted) << arm2.reason;
  ASSERT_NE(arm2.arm_id, arm1.arm_id);
  ASSERT_TRUE(register_cmd(arm2.arm_id, "run_after_reset").accepted);
  for (int i = 0; i < 6 && !status_.permitted; ++i) {
    publish_readiness();
    publish_run_step(arm2.arm_id, "run_after_reset", false, 0.2, 0.05, Assessment::CLEAR);
    wait_for_next_status();
  }
  EXPECT_TRUE(status_.armed);
  EXPECT_TRUE(status_.permitted) << status_.reason;
  EXPECT_EQ(status_.identity.run_id, "run_after_reset");
}

TEST_F(RunPhaseStateMachine, RetainedResultSurvivesResetArmAndStopWithoutRun)
{
  wait_until_ready();
  // Stop from Disarmed or Armed leaves retained result empty.
  ASSERT_TRUE(stop_cmd().accepted);
  const auto arm1 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm1.accepted);
  ASSERT_TRUE(stop_cmd().accepted);
  wait_for_next_status();
  EXPECT_TRUE(status_.revoked_run_id.empty());
  EXPECT_EQ(status_.revoked_outcome, 0);
  EXPECT_TRUE(status_.revoked_reason.empty());

  // Run 1 terminates with FAULTED -> retained.
  const auto arm2 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm2.accepted);
  ASSERT_TRUE(register_cmd(arm2.arm_id, "retained_run_1").accepted);
  publish_readiness();
  publish_run_step(arm2.arm_id, "retained_run_1", true, 0.0, 0.0, Assessment::OCCUPIED);
  wait_for_next_status();
  ASSERT_TRUE(fault_cmd(arm2.arm_id, "retained_run_1", "Run 1 fault").accepted);
  wait_for_next_status();
  EXPECT_EQ(status_.revoked_run_id, "retained_run_1");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Run 1 fault");

  // Reset -> Arm -> Stop (without a run) preserves retained_run_1!
  wait_until_ready();
  ASSERT_TRUE(reset_cmd(status_.revision).accepted);
  const auto arm3 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm3.accepted);
  ASSERT_TRUE(stop_cmd().accepted);
  wait_for_next_status();
  EXPECT_EQ(status_.revoked_run_id, "retained_run_1");
  EXPECT_EQ(status_.revoked_outcome, Outcome::FAULTED);
  EXPECT_EQ(status_.revoked_reason, "Run 1 fault");

  // Run 2 terminates with CANCELLED -> updates retained result.
  const auto arm4 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm4.accepted);
  ASSERT_TRUE(register_cmd(arm4.arm_id, "retained_run_2").accepted);
  ASSERT_TRUE(cancel_cmd(arm4.arm_id, "retained_run_2").accepted);
  wait_for_next_status();
  EXPECT_EQ(status_.revoked_run_id, "retained_run_2");
  EXPECT_EQ(status_.revoked_outcome, Outcome::CANCELLED);
  EXPECT_EQ(status_.revoked_reason, "Action cancellation");
}

class PhysicalCadence : public RunPhaseStateMachine
{
protected:
  int64_t control_period_ms() const override {return 50;}
};

TEST_F(PhysicalCadence, OperatorStopPublishesNeutralWithoutWaitingForPeriodicTick)
{
  wait_until_ready();
  const auto arm = arm_cmd(status_.revision);
  ASSERT_TRUE(arm.accepted) << arm.reason;
  ASSERT_TRUE(register_cmd(arm.arm_id, "physical_stop").accepted);
  for (int i = 0; i < 8 && (!status_.permitted || authorized_log_.back().command.drive.speed <= 0.0); ++i) {
    publish_readiness();
    publish_run_step(arm.arm_id, "physical_stop", false, 0.20, 0.25, Assessment::CLEAR);
    wait_for_next_status();
  }
  ASSERT_GT(authorized_log_.back().command.drive.speed, 0.0);
  const size_t before = authorized_log_.size();
  ASSERT_TRUE(stop_cmd().accepted);
  executor_->spin_some();
  ASSERT_GT(authorized_log_.size(), before);
  EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
  EXPECT_FALSE(status_.permitted);
}

TEST_F(RunPhaseStateMachine, NeutralDriveIsPublishedImmediatelyOnTerminationAndDriveTransitions)
{
  wait_until_ready();

  auto drive_and_verify_moving = [&](const std::string & run_id) -> std::string {
    const auto arm = arm_cmd(status_.revision);
    EXPECT_TRUE(arm.accepted) << arm.reason;
    EXPECT_TRUE(register_cmd(arm.arm_id, run_id).accepted);
    for (int i = 0; i < 6 && (!status_.permitted || authorized_log_.back().command.drive.speed <= 0.0); ++i) {
      publish_readiness();
      publish_run_step(arm.arm_id, run_id, false, 0.20, 0.25, Assessment::CLEAR);
      wait_for_next_status();
    }
    EXPECT_TRUE(status_.permitted) << status_.reason;
    EXPECT_GT(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_NE(authorized_log_.back().command.drive.steering_angle, 0.0);
    return arm.arm_id;
  };

  // 1. Immediate neutral on Stop while driving.
  drive_and_verify_moving("neutral_stop");
  {
    const size_t before = authorized_log_.size();
    const auto reply = stop_cmd();
    executor_->spin_some();
    ASSERT_TRUE(reply.accepted);
    ASSERT_GT(authorized_log_.size(), before);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
  }

  // 2. Immediate neutral on Cancel while driving.
  {
    const auto arm_id = drive_and_verify_moving("neutral_cancel");
    const size_t before = authorized_log_.size();
    const auto reply = cancel_cmd(arm_id, "neutral_cancel");
    executor_->spin_some();
    ASSERT_TRUE(reply.accepted);
    ASSERT_GT(authorized_log_.size(), before);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
  }

  // 3. Immediate neutral on Fault while driving.
  {
    const auto arm_id = drive_and_verify_moving("neutral_fault");
    const size_t before = authorized_log_.size();
    const auto reply = fault_cmd(arm_id, "neutral_fault", "Immediate fault");
    executor_->spin_some();
    ASSERT_TRUE(reply.accepted);
    ASSERT_GT(authorized_log_.size(), before);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
    wait_until_ready();
    ASSERT_TRUE(reset_cmd(status_.revision).accepted);
  }

  // 4. Driving -> Hold -> Driving -> Obstacle Veto -> Driving -> Fault transition (single-tick neutral),
  //    then Complete with immediate neutral.
  {
    const auto arm_id = drive_and_verify_moving("neutral_transitions");

    // Transition driving -> hold: very next tick must publish speed == 0, steering == 0.
    const size_t before_hold = authorized_log_.size();
    publish_readiness();
    publish_run_step(arm_id, "neutral_transitions", true, 0.0, 0.25, Assessment::CLEAR);
    wait_for_next_status();
    ASSERT_GT(authorized_log_.size(), before_hold);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
    EXPECT_EQ(status_.reason, "Mission hold");

    // Resume driving, then trigger obstacle veto.
    for (int i = 0; i < 4 && !status_.permitted; ++i) {
      publish_readiness();
      publish_run_step(arm_id, "neutral_transitions", false, 0.20, 0.25, Assessment::CLEAR);
      wait_for_next_status();
    }
    ASSERT_TRUE(status_.permitted);
    const size_t before_veto = authorized_log_.size();
    publish_readiness();
    publish_run_step(arm_id, "neutral_transitions", false, 0.20, 0.25, Assessment::OCCUPIED, 0.05);
    wait_for_next_status();
    ASSERT_GT(authorized_log_.size(), before_veto);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
    EXPECT_EQ(status_.reason, "Obstacle veto in stopping envelope");

    // Resume driving, then trigger assessment fault (UNKNOWN coverage).
    for (int i = 0; i < 4 && !status_.permitted; ++i) {
      publish_readiness();
      publish_run_step(arm_id, "neutral_transitions", false, 0.20, 0.25, Assessment::CLEAR);
      wait_for_next_status();
    }
    ASSERT_TRUE(status_.permitted);
    const size_t before_unknown = authorized_log_.size();
    publish_readiness();
    publish_run_step(arm_id, "neutral_transitions", false, 0.20, 0.25, Assessment::UNKNOWN);
    wait_for_next_status();
    ASSERT_GT(authorized_log_.size(), before_unknown);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
    EXPECT_TRUE(status_.faulted);
    wait_until_ready();
    ASSERT_TRUE(reset_cmd(status_.revision).accepted);
  }

  // 5. Immediate neutral on Complete.
  {
    const auto arm = arm_cmd(status_.revision);
    ASSERT_TRUE(arm.accepted);
    ASSERT_TRUE(register_cmd(arm.arm_id, "neutral_complete").accepted);
    const auto dwell_end = Clock::now() + 220ms;
    while (Clock::now() < dwell_end) {
      publish_readiness();
      publish_run_step(arm.arm_id, "neutral_complete", true, 0.0, 0.0, Assessment::OCCUPIED, 0.20, 0.20);
      pump_for(10ms);
    }
    const size_t before_complete = authorized_log_.size();
    const auto reply = complete_cmd(arm.arm_id, "neutral_complete", status_.revision);
    executor_->spin_some();
    ASSERT_TRUE(reply.accepted) << reply.reason;
    ASSERT_GT(authorized_log_.size(), before_complete);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.speed, 0.0);
    EXPECT_DOUBLE_EQ(authorized_log_.back().command.drive.steering_angle, 0.0);
    EXPECT_FALSE(status_.permitted);
    EXPECT_EQ(status_.revoked_outcome, Outcome::COMPLETED);
  }
}

TEST_F(RunPhaseStateMachine, EndedRunDiscardsDwellRequestsAssessmentAndIntentBeforeNextRun)
{
  wait_until_ready();

  // Run 1 builds a complete finish dwell, requests, candidate, proven_finish, and intent.
  const auto arm1 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm1.accepted);
  ASSERT_TRUE(register_cmd(arm1.arm_id, "dispose_run_1").accepted);
  const auto dwell_end = Clock::now() + 200ms;
  while (Clock::now() < dwell_end) {
    publish_readiness();
    publish_run_step(arm1.arm_id, "dispose_run_1", true, 0.0, 0.0, Assessment::OCCUPIED, 0.20, 0.20);
    pump_for(10ms);
  }
  const uint64_t qualified_rev = status_.revision;
  ASSERT_TRUE(stop_cmd().accepted);
  wait_for_next_status();
  ASSERT_FALSE(status_.armed);

  // Run 2 starts fresh: old dwell, requests, assessment, and intent must not leak.
  const auto arm2 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm2.accepted);
  ASSERT_TRUE(register_cmd(arm2.arm_id, "dispose_run_2").accepted);
  // Activate Run 2 with Intent ONLY (no Request/Assessment yet).
  publish_readiness();
  publish_run_step(arm2.arm_id, "dispose_run_2", true, 0.0, 0.0, Assessment::OCCUPIED, 0.20, 0.20, false);
  wait_for_next_status();
  EXPECT_EQ(status_.identity.run_id, "dispose_run_2");
  EXPECT_FALSE(status_.permitted);
  // Old qualified dwell cannot complete Run 2.
  EXPECT_FALSE(complete_cmd(arm2.arm_id, "dispose_run_2", qualified_rev).accepted);
  EXPECT_FALSE(complete_cmd(arm2.arm_id, "dispose_run_2", status_.revision).accepted);
  // Without Run 2's own Request+Assessment, Run 2 reports missing assessment (not Run 1's candidate).
  EXPECT_EQ(status_.reason, "Request-bound scan assessment missing or expired");

  // Run 2 builds its own fresh evidence and dwell, and completes cleanly.
  const auto dwell2_end = Clock::now() + 200ms;
  while (Clock::now() < dwell2_end) {
    publish_readiness();
    publish_run_step(arm2.arm_id, "dispose_run_2", true, 0.0, 0.0, Assessment::OCCUPIED, 0.20, 0.20);
    pump_for(10ms);
  }
  const auto completion = complete_cmd(arm2.arm_id, "dispose_run_2", status_.revision);
  EXPECT_TRUE(completion.accepted) << completion.reason;
  EXPECT_EQ(status_.revoked_run_id, "dispose_run_2");
  EXPECT_EQ(status_.revoked_outcome, Outcome::COMPLETED);
}

TEST_F(BasicRunPhaseStateMachine, ReservedAndActiveBasicStateIsDiscardedAcrossEndedRuns)
{
  wait_until_ready();

  // Reserve Run 1, deliver TaskState with high phase (BYPASS) and high progress (5.0 m), then Stop.
  const auto arm1 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm1.accepted);
  ASSERT_TRUE(register_cmd(arm1.arm_id, "basic_dispose_1").accepted);
  basic_phase_ = BasicState::BYPASS;
  basic_progress_ = 5.0;
  publish_readiness();
  {
    const auto now = node_->now();
    uamc_interfaces::msg::RunIdentity identity;
    identity.session_id = "test_session";
    identity.arm_id = arm1.arm_id;
    identity.run_id = "basic_dispose_1";
    basic_->publish(basic_task_state(
      now, identity, basic_phase_, false, basic_progress_, 1, now, last_readiness_stamp_,
      last_readiness_stamp_));
    executor_->spin_some();
  }
  ASSERT_TRUE(stop_cmd().accepted);
  wait_for_next_status();

  // Start Run 2 at lower phase (APPROACH_CROSSWALK) and lower progress (0.0 m).
  // If Reserved::task_state had leaked, the epoch checks would reject Run 2.
  const auto arm2 = arm_cmd(status_.revision);
  ASSERT_TRUE(arm2.accepted);
  ASSERT_TRUE(register_cmd(arm2.arm_id, "basic_dispose_2").accepted);
  basic_phase_ = BasicState::APPROACH_CROSSWALK;
  basic_progress_ = 0.0;
  last_basic_phase_ = BasicState::FAULT;
  for (int i = 0; i < 6 && !status_.permitted; ++i) {
    publish_readiness();
    publish_run_step(arm2.arm_id, "basic_dispose_2", false, 0.12, 0.0, Assessment::CLEAR);
    wait_for_next_status();
  }
  EXPECT_EQ(status_.identity.run_id, "basic_dispose_2");
  EXPECT_TRUE(status_.permitted) << status_.reason;
}
}  // namespace
