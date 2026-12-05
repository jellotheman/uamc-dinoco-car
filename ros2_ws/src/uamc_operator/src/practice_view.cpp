#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <functional>
#include <string>

#include <QApplication>
#include <QFile>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QImage>
#include <QJsonDocument>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include "course_view.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status.hpp"
#include "uamc_interfaces/msg/authorized_drive.hpp"
#include "uamc_interfaces/msg/drive_request.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"
#include "uamc_interfaces/msg/mission_status.hpp"
#include "uamc_interfaces/msg/motion_feedback.hpp"
#include "uamc_interfaces/msg/recorder_status.hpp"
#include "uamc_interfaces/msg/stopping_assessment.hpp"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/mission_status_v2.hpp"
#include "uamc_interfaces/msg/drive_request_v2.hpp"
#include "uamc_interfaces/msg/authorized_drive_v2.hpp"
#include "uamc_interfaces/msg/stopping_assessment_v2.hpp"
#include "uamc_interfaces/srv/arm_authority.hpp"
#include "uamc_interfaces/srv/reset_authority.hpp"
#include "uamc_interfaces/srv/stop_authority.hpp"

namespace uamc
{
namespace
{
using namespace std::chrono_literals;
using SteadyClock = std::chrono::steady_clock;
using Run = uamc_interfaces::action::DrivePractice;
using Arm = uamc_interfaces::srv::ArmAuthority;
using Reset = uamc_interfaces::srv::ResetAuthority;
using Stop = uamc_interfaces::srv::StopAuthority;
using Authority = uamc_interfaces::msg::AuthorityStatus;
using Authorized = uamc_interfaces::msg::AuthorizedDrive;
using DriveRequest = uamc_interfaces::msg::DriveRequest;
using Lane = uamc_interfaces::msg::LaneObservation;
using Mission = uamc_interfaces::msg::MissionStatus;
using Motion = uamc_interfaces::msg::MotionFeedback;
using Recorder = uamc_interfaces::msg::RecorderStatus;
using Stopping = uamc_interfaces::msg::StoppingAssessment;
using Truth = geometry_msgs::msg::PoseStamped;
using Image = sensor_msgs::msg::Image;
using Scan = sensor_msgs::msg::LaserScan;

QJsonObject read_settings(const std::string & path)
{
  QFile file(QString::fromStdString(path));
  if (file.open(QIODevice::ReadOnly)) {
    return QJsonDocument::fromJson(file.readAll()).object();
  }
  return {};
}

template<typename Message>
struct Observation
{
  typename Message::ConstSharedPtr item;
  SteadyClock::time_point received{};
  int64_t stamp{};

  bool update(typename Message::ConstSharedPtr incoming, const builtin_interfaces::msg::Time & source)
  {
    const auto time = static_cast<int64_t>(source.sec) * 1000000000 + source.nanosec;
    if (time <= 0 || (item && time < stamp)) {
      return false;
    }
    if (!item || stamp != time) {
      received = SteadyClock::now();
    }
    stamp = time;
    item = std::move(incoming);
    return true;
  }

  bool current(int64_t now) const
  {
    const auto age = now - stamp;
    return item && stamp > 0 && age >= -10000000 && age <= 600000000 &&
      SteadyClock::now() - received <= 900ms;
  }
};

QString text(const std::string & value) {return QString::fromStdString(value);}

double heading(const geometry_msgs::msg::Quaternion & q)
{
  return std::atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y*q.y + q.z*q.z));
}

QString speed(double value) {return QString::number(value, 'f', 3) + " m/s";}
}  // namespace

class PracticeView : public QWidget
{
public:
  explicit PracticeView(std::shared_ptr<rclcpp::Node> node)
  : node_(std::move(node))
  {
    const std::string path = node_->declare_parameter("settings_path", "");
    replay_ = node_->declare_parameter("replay", false);
    legacy_replay_topics_ = node_->declare_parameter<std::vector<std::string>>("legacy_replay_topics", std::vector<std::string>{});
    capture_end_reason_ = node_->declare_parameter("capture_end_reason", "");
    settings_ = read_settings(path);
    task_ = settings_.value("task").toString("obstacle_stop").toStdString();
    session_ = settings_.value("session_id").toString().toStdString();
    backend_ = settings_.value("backend_session_id").toString().toStdString();
    const auto profile = settings_.value("profile").toObject();
    laser_x_ = profile.value("laser_x").toDouble();
    laser_y_ = profile.value("laser_y").toDouble();
    build_window();
    connect_sources();
    if (!replay_) {
      arm_client_ = node_->create_client<Arm>("/authority/arm");
      reset_client_ = node_->create_client<Reset>("/authority/reset");
      stop_client_ = node_->create_client<Stop>("/authority/stop");
      action_ = rclcpp_action::create_client<Run>(node_, "/mission/drive_practice");
    }
    executor_.add_node(node_);
    auto * timer = new QTimer(this);
    connect(timer, &QTimer::timeout, this, [this]() {
      if (!rclcpp::ok()) {
        close();
        return;
      }
      executor_.spin_some(15ms);
      refresh();
    });
    timer->start(50);
  }

private:
  void build_window()
  {
    const bool basic = task_ == "basic_heat";
    const QString task_title = basic ? "Basic Heat practice" : "Qualification practice";
    const QString window_title = basic ? "UAMC Basic Heat practice" : "UAMC qualification practice";
    setWindowTitle(replay_ ? "UAMC practice recording" : window_title);
    auto * window_layout = new QVBoxLayout(this);
    auto * title = new QLabel(replay_ ? task_title + " recording" : task_title);
    QFont font = title->font();
    font.setPointSize(font.pointSize() + 6);
    font.setBold(true);
    title->setFont(font);
    window_layout->addWidget(title);
    const auto profile = settings_.value("profile").toObject().value("profile_revision").toString();
    const auto scene_object = settings_.value("scene").toObject();
    const auto scene = scene_object.value("scene_revision").toString();
    const auto spawn = scene_object.value("spawn").toObject();
    auto * setup = new QLabel(
      QString("%1  |  %2  |  %3  |  %4\n"
              "Start (%5, %6) m, heading %7 rad  |  Obstacle %8")
      .arg(replay_ ? "Historical simulation" : "Simulation",
           basic ? "Autonomous Basic Heat" : "Autonomous obstacle stop", profile, scene)
      .arg(spawn.value("x").toDouble(), 0, 'f', 2)
      .arg(spawn.value("y").toDouble(), 0, 'f', 2)
      .arg(spawn.value("yaw").toDouble(), 0, 'f', 2)
      .arg(settings_.value("obstacle").toString()));
    setup->setWordWrap(true);
    window_layout->addWidget(setup);

    auto * body = new QHBoxLayout;
    auto * course_panel = new QVBoxLayout;
    auto * views = new QHBoxLayout;
    auto * overhead = new QPushButton("Overhead");
    auto * follow = new QPushButton("Follow car");
    views->addWidget(overhead);
    views->addWidget(follow);
    views->addStretch();
    course_panel->addLayout(views);
    course_ = new CourseView(settings_, this);
    course_panel->addWidget(course_, 1);
    connect(overhead, &QPushButton::clicked, this, [this]() {course_->set_follow(false);});
    connect(follow, &QPushButton::clicked, this, [this]() {course_->set_follow(true);});
    body->addLayout(course_panel, 3);

    auto * details = new QVBoxLayout;
    camera_view_ = new QLabel("Camera unknown");
    camera_view_->setMinimumSize(280, 200);
    camera_view_->setAlignment(Qt::AlignCenter);
    camera_view_->setFrameStyle(QFrame::Box);
    camera_view_->setStyleSheet("background: #28333f; color: #f4f6f8;");
    details->addWidget(camera_view_);
    camera_state_ = add_label(details);
    assessment_view_ = add_label(details);
    details->addStretch();
    body->addLayout(details, 2);
    window_layout->addLayout(body, 1);

    auto * status = new QHBoxLayout;
    auto * run_group = new QGroupBox(replay_ ? "Recorded run" : "Live run");
    auto * run_layout = new QVBoxLayout(run_group);
    authority_view_ = add_label(run_layout);
    mission_view_ = add_label(run_layout);
    motion_view_ = add_label(run_layout);
    result_view_ = add_label(run_layout);
    result_view_->setTextFormat(Qt::PlainText);
    status->addWidget(run_group, 3);
    auto * control_group = new QGroupBox(replay_ ? "Playback" : "Operator controls");
    auto * control_layout = new QVBoxLayout(control_group);
    if (!replay_) {
      auto * buttons = new QHBoxLayout;
      arm_ = new QPushButton("Arm");
      start_ = new QPushButton("Start");
      stop_ = new QPushButton("Stop");
      stop_->setStyleSheet("QPushButton { background-color: #9b2c36; color: white; font-weight: bold; }");
      reset_ = new QPushButton("Reset fault");
      for (auto * button : {arm_, start_, stop_, reset_}) {
        buttons->addWidget(button);
        button->setMinimumHeight(34);
      }
      control_layout->addLayout(buttons);
      connect(arm_, &QPushButton::clicked, this, [this]() {operate_arm();});
      connect(start_, &QPushButton::clicked, this, [this]() {start_run();});
      connect(stop_, &QPushButton::clicked, this, [this]() {operate_stop();});
      connect(reset_, &QPushButton::clicked, this, [this]() {operate_reset();});
    }
    operation_view_ = add_label(control_layout);
    operation_view_->setText(replay_ ? "Read-only playback" : "Waiting for session status");
    recorder_view_ = add_label(control_layout);
    status->addWidget(control_group, 2);
    window_layout->addLayout(status);
    resize(1040, 700);
  }

  QLabel * add_label(QVBoxLayout * layout)
  {
    auto * label = new QLabel;
    label->setWordWrap(true);
    label->setTextInteractionFlags(Qt::TextSelectableByMouse);
    layout->addWidget(label);
    return label;
  }

  template<typename Message>
  void subscribe(const char * topic, Observation<Message> & observation, const rclcpp::QoS & qos)
  {
    auto * source = &observation;
    subscribers_.push_back(node_->create_subscription<Message>(topic, qos,
      [source](typename Message::ConstSharedPtr item) {source->update(item, item->header.stamp);}));
  }

  template<typename Legacy, typename Current, typename Convert, typename Receive>
  void subscribe_versioned(const std::string & topic, const rclcpp::QoS & qos,
    Convert convert, Receive receive)
  {
    const bool legacy = replay_ && std::find(legacy_replay_topics_.begin(),
      legacy_replay_topics_.end(), topic) != legacy_replay_topics_.end();
    if (legacy) {
      subscribers_.push_back(node_->create_subscription<Legacy>(topic, qos, receive));
    } else {
      subscribers_.push_back(node_->create_subscription<Current>(topic, qos,
        [convert, receive](typename Current::ConstSharedPtr item) {receive(convert(*item));}));
    }
  }

  void connect_sources()
  {
    auto identity = [](auto & old, const auto & current) {
        old.session_id = current.identity.session_id;
        old.arm_id = current.identity.arm_id;
        old.run_id = current.identity.run_id;
      };
    auto authority_convert = [identity](const auto & m) {
        auto out = std::make_shared<Authority>();
        identity(*out, m); out->header = m.header; out->revision = m.revision;
        out->backend_session_id = m.backend_session_id; out->ready = m.ready;
        out->armed = m.armed; out->permitted = m.permitted; out->faulted = m.faulted;
        out->reason = m.reason; return out;
      };
    auto mission_convert = [identity](const auto & m) {
        auto out = std::make_shared<Mission>();
        identity(*out, m); out->header = m.header; out->task = m.task;
        out->phase = m.phase; out->reason = m.reason; out->progress_m = m.progress_m;
        out->outcome = m.outcome; return out;
      };
    subscribe_versioned<Authority, uamc_interfaces::msg::AuthorityStatusV2>(
      "/authority/status", rclcpp::QoS(10), authority_convert,
      [this](Authority::ConstSharedPtr m) {authority_.update(m, m->header.stamp);});
    subscribe_versioned<Mission, uamc_interfaces::msg::MissionStatusV2>(
      "/mission/status", rclcpp::QoS(10), mission_convert,
      [this](Mission::ConstSharedPtr m) {mission_.update(m, m->header.stamp);});
    subscribe("/feedback/motion", measured_, rclcpp::QoS(10));
    subscribe("/session/recorder", recorder_, rclcpp::QoS(10));
    subscribe("/sim/truth", truth_, rclcpp::SensorDataQoS());
    subscribe("/scan", scan_, rclcpp::SensorDataQoS());
    subscribe_versioned<Stopping, uamc_interfaces::msg::StoppingAssessmentV2>(
      "/perception/stopping", rclcpp::QoS(10), [](const auto & m) {
        auto out = std::make_shared<Stopping>(); out->header = m.header; out->reason = m.reason;
        return out;
      }, [this](Stopping::ConstSharedPtr m) {stopping_.update(m, m->header.stamp);});
    subscribers_.push_back(node_->create_subscription<Lane>("/perception/lane", 5,
      [this](Lane::ConstSharedPtr item) {lane_.update(item, item->path.header.stamp);}));
    subscribe_versioned<DriveRequest, uamc_interfaces::msg::DriveRequestV2>(
      replay_ ? "/historical/drive/request" : "/drive/request", rclcpp::QoS(5),
      [identity](const auto & m) {
        auto out = std::make_shared<DriveRequest>(); identity(*out, m); out->command = m.command;
        return out;
      }, [this](DriveRequest::ConstSharedPtr m) {requested_.update(m, m->command.header.stamp);});
    subscribe_versioned<Authorized, uamc_interfaces::msg::AuthorizedDriveV2>(
      replay_ ? "/historical/drive/authorized" : "/drive/authorized", rclcpp::QoS(5),
      [identity](const auto & m) {
        auto out = std::make_shared<Authorized>(); identity(*out, m); out->command = m.command;
        out->backend_session_id = m.backend_session_id; return out;
      }, [this](Authorized::ConstSharedPtr m) {authorized_.update(m, m->command.header.stamp);});
    subscribe_versioned<Mission, uamc_interfaces::msg::MissionStatusV2>(
      "/mission/result", rclcpp::QoS(1).transient_local(), mission_convert,
      [this](Mission::ConstSharedPtr item) {
        if (item->session_id == session_ && item->outcome != 0 &&
          (!result_ || (item->run_id != result_->run_id &&
          rclcpp::Time(item->header.stamp) > rclcpp::Time(result_->header.stamp))))
        {
          result_ = std::move(item);
        }
      });
    subscribers_.push_back(node_->create_subscription<Image>("/camera/image_raw",
      rclcpp::SensorDataQoS(), [this](Image::ConstSharedPtr item) {
        if (!camera_.update(item, item->header.stamp)) {
          return;
        }
        QImage::Format format = QImage::Format_Invalid;
        int channels = 0;
        if (item->encoding == "rgb8" || item->encoding == "bgr8") {
          format = item->encoding == "rgb8" ? QImage::Format_RGB888 : QImage::Format_BGR888;
          channels = 3;
        } else if (item->encoding == "mono8") {
          format = QImage::Format_Grayscale8;
          channels = 1;
        }
        if (format == QImage::Format_Invalid || item->step < item->width * channels ||
          item->data.size() < static_cast<size_t>(item->step) * item->height)
        {
          camera_image_ = QImage();
        } else {
          camera_image_ = QImage(item->data.data(), item->width, item->height, item->step, format).copy();
        }
      }));
  }

  bool authority_current(int64_t now) const
  {
    return authority_.current(now) && authority_.item->session_id == session_;
  }

  void retire_service_request()
  {
    if (retire_service_) {
      retire_service_();
      retire_service_ = {};
    }
  }

  template<typename Service>
  void operate(const typename rclcpp::Client<Service>::SharedPtr & client,
    typename Service::Request::SharedPtr request, const QString & label, bool direct_stop)
  {
    retire_service_request();
    pending_operation_.reset();
    start_unresolved_ = false;
    const auto request_id = ++operation_id_;
    if (session_.empty() || !client->service_is_ready() ||
      (!direct_stop && !authority_current(node_->now().nanoseconds())))
    {
      operation_view_->setText(label + " delivery unavailable");
      return;
    }
    request->session_id = session_;
    pending_operation_ = SteadyClock::now();
    operation_view_->setText(label + " pending");
    const auto sent = client->async_send_request(
      request, [this, request_id, label](typename rclcpp::Client<Service>::SharedFuture future) {
        const auto & reply = future.get()->reply;
        if (request_id != operation_id_ || !pending_operation_ || reply.session_id != session_) {
          return;
        }
        retire_service_ = {};
        pending_operation_.reset();
        operation_view_->setText(
          label + (reply.accepted ? " accepted. " : " rejected. ") + text(reply.reason));
      });
    retire_service_ = [client, id = sent.request_id]() {client->remove_pending_request(id);};
  }

  void operate_arm()
  {
    auto request = std::make_shared<Arm::Request>();
    if (authority_.item) {request->expected_revision = authority_.item->revision;}
    operate<Arm>(arm_client_, request, "Arm", false);
  }

  void operate_reset()
  {
    auto request = std::make_shared<Reset::Request>();
    if (authority_.item) {request->expected_revision = authority_.item->revision;}
    operate<Reset>(reset_client_, request, "Reset", false);
  }

  void operate_stop()
  {
    operate<Stop>(stop_client_, std::make_shared<Stop::Request>(), "Stop", true);
  }

  void start_run()
  {
    if (!authority_current(node_->now().nanoseconds()) || !action_->action_server_is_ready()) {
      operation_view_->setText("Start delivery unavailable");
      return;
    }
    Run::Goal goal;
    goal.session_id = session_;
    goal.arm_id = authority_.item->arm_id;
    goal.task = task_;
    retire_service_request();
    attempted_arm_ = goal.arm_id;
    start_unresolved_ = true;
    const auto request_id = ++operation_id_;
    pending_operation_ = SteadyClock::now();
    operation_view_->setText("Start pending");
    auto options = rclcpp_action::Client<Run>::SendGoalOptions();
    options.goal_response_callback = [this, request_id](auto handle) {
        if (request_id != operation_id_ || !pending_operation_ || handle) {
          return;
        }
        pending_operation_.reset();
        operation_view_->setText("Start rejected");
        attempted_arm_.clear();
        start_unresolved_ = false;
      };
    action_->async_send_goal(goal, options);
  }

  void refresh_course(int64_t now)
  {
    std::optional<Pose2d> car;
    std::vector<QPointF> lane;
    std::vector<QPointF> scan;
    if (truth_.current(now)) {
      const auto & pose = truth_.item->pose;
      car = Pose2d{pose.position.x, pose.position.y, heading(pose.orientation)};
    }
    if (lane_.current(now) && lane_.item->valid) {
      for (const auto & sample : lane_.item->path.poses) {
        lane.emplace_back(sample.pose.position.x, sample.pose.position.y);
      }
    }
    if (scan_.current(now)) {
      const auto & data = *scan_.item;
      double angle = data.angle_min;
      for (const auto range : data.ranges) {
        if (std::isfinite(range) && range >= data.range_min && range <= data.range_max) {
          scan.emplace_back(laser_x_ + range * std::cos(angle), laser_y_ + range * std::sin(angle));
        }
        angle += data.angle_increment;
      }
    }
    course_->update_observations(car, std::move(lane), std::move(scan));
    if (!camera_image_.isNull() && camera_.current(now)) {
      camera_view_->setPixmap(QPixmap::fromImage(camera_image_).scaled(
        camera_view_->size(), Qt::KeepAspectRatio, Qt::SmoothTransformation));
      const auto age_ms = std::max<int64_t>(0, (now - camera_.stamp) / 1000000);
      camera_state_->setText(QString("Camera current (%1 ms)  |  Scan %2  |  Lane %3")
        .arg(age_ms).arg(scan_.current(now) ? "current" : "unknown",
          lane_.current(now) ? (lane_.item->valid ? "observed" : "invalid") : "unknown"));
    } else {
      camera_view_->setText(camera_.item ? "Camera stale or invalid" : "Camera unknown");
      camera_state_->setText(QString("Scan %1  |  Lane %2")
        .arg(scan_.current(now) ? "current" : "unknown",
          lane_.current(now) ? (lane_.item->valid ? "observed" : "invalid") : "unknown"));
    }
    assessment_view_->setText(stopping_.current(now) ?
      "Stopping assessment: " + text(stopping_.item->reason) : "Stopping assessment unknown");
  }

  void refresh()
  {
    const auto now = node_->now().nanoseconds();
    const bool live_authority = authority_current(now);
    if (live_authority) {
      const auto & auth = *authority_.item;
      const QString state = auth.faulted ? "Fault latched" :
        (auth.armed ? "Armed" : (auth.ready ? "Ready and disarmed" : "Disarmed"));
      authority_view_->setText(state + "  |  Permission " + (auth.permitted ? "granted" : "withdrawn") +
        "\n" + text(auth.reason));
    } else {
      authority_view_->setText("Readiness and motion permission unknown");
    }
    const bool live_mission = live_authority && mission_.current(now) &&
      mission_.item->session_id == session_ && mission_.item->run_id == authority_.item->run_id &&
      mission_.item->outcome == 0;
    if (live_mission) {
      mission_view_->setText(QString("%1  |  %2 m  |  %3").arg(text(mission_.item->phase))
        .arg(mission_.item->progress_m, 0, 'f', 2).arg(text(mission_.item->reason)));
    } else if (live_authority && authority_.item->run_id.empty()) {
      mission_view_->setText("No active run");
    } else {
      mission_view_->setText("Run progress unknown");
    }

    const bool live_motion = measured_.current(now) && measured_.item->backend_session_id == backend_ &&
      measured_.item->valid;
    const bool current_request = live_authority && requested_.current(now) &&
      requested_.item->session_id == session_ && !authority_.item->run_id.empty() &&
      requested_.item->run_id == authority_.item->run_id;
    const bool current_command = live_authority && authorized_.current(now) &&
      authorized_.item->session_id == session_ && authorized_.item->backend_session_id == backend_ &&
      authorized_.item->arm_id == authority_.item->arm_id &&
      authorized_.item->run_id == authority_.item->run_id;
    motion_view_->setText(QString("Requested %1  |  Authorized %2  |  Measured %3")
      .arg(current_request ? speed(requested_.item->command.drive.speed) : "unknown",
        current_command ? speed(authorized_.item->command.drive.speed) : "unknown",
        live_motion ? speed(measured_.item->speed_mps) : "unknown"));
    if (result_) {
      const QString outcome = result_->outcome == Run::Result::COMPLETED ? "Completed" :
        (result_->outcome == Run::Result::CANCELLED ? "Cancelled" : "Faulted");
      result_view_->setText(QString("Confirmed result: %1  |  %2\nRun %3")
        .arg(outcome, text(result_->reason), text(result_->run_id)));
    } else if (replay_ && !capture_end_reason_.empty()) {
      result_view_->setText("No confirmed result\nCapture end: " + text(capture_end_reason_));
    } else {
      result_view_->setText("No confirmed result");
    }
    if (recorder_.current(now)) {
      recorder_view_->setText(QString("Recording: %1\n%2")
        .arg(text(recorder_.item->reason), text(recorder_.item->path)));
    } else {
      recorder_view_->setText(replay_ ? "Recording state unavailable at playback position" : "Recorder status unknown");
    }
    refresh_course(now);
    if (replay_) {
      return;
    }
    confirm_start(live_authority);
    if (pending_operation_ && SteadyClock::now() - *pending_operation_ > 2s) {
      retire_service_request();
      pending_operation_.reset();
      ++operation_id_;
      operation_view_->setText("Command reply unknown. See current run and authority status.");
    }
    arm_->setEnabled(live_authority && !pending_operation_ && authority_.item->ready &&
      !authority_.item->armed && !authority_.item->faulted);
    start_->setEnabled(live_authority && !pending_operation_ && authority_.item->ready &&
      authority_.item->armed && authority_.item->run_id.empty() &&
      attempted_arm_ != authority_.item->arm_id);
    stop_->setEnabled(true);
    reset_->setEnabled(live_authority && !pending_operation_ && authority_.item->ready &&
      authority_.item->faulted);
  }

  void confirm_start(bool live_authority)
  {
    if (!start_unresolved_) {
      return;
    }
    const bool running = live_authority && authority_.item->arm_id == attempted_arm_ &&
      !authority_.item->run_id.empty();
    const bool finished = result_ && result_->arm_id == attempted_arm_ && !result_->run_id.empty();
    if (running || finished) {
      operation_view_->setText(finished ? "Start confirmed by mission result" :
        "Start confirmed by live authority");
      start_unresolved_ = false;
      pending_operation_.reset();
      ++operation_id_;
    }
  }

  std::shared_ptr<rclcpp::Node> node_;
  rclcpp::executors::SingleThreadedExecutor executor_;
  QJsonObject settings_;
  std::string task_;
  std::string session_;
  std::string backend_;
  std::string capture_end_reason_;
  bool replay_{false};
  double laser_x_{};
  double laser_y_{};
  Observation<Authority> authority_;
  Observation<Mission> mission_;
  Observation<Motion> measured_;
  Observation<DriveRequest> requested_;
  Observation<Authorized> authorized_;
  Observation<Recorder> recorder_;
  Observation<Truth> truth_;
  Observation<Image> camera_;
  Observation<Scan> scan_;
  Observation<Lane> lane_;
  Observation<Stopping> stopping_;
  Mission::ConstSharedPtr result_;
  QImage camera_image_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscribers_;
  rclcpp::Client<Arm>::SharedPtr arm_client_;
  rclcpp::Client<Reset>::SharedPtr reset_client_;
  rclcpp::Client<Stop>::SharedPtr stop_client_;
  rclcpp_action::Client<Run>::SharedPtr action_;
  std::optional<SteadyClock::time_point> pending_operation_;
  std::function<void()> retire_service_;
  std::vector<std::string> legacy_replay_topics_;
  uint64_t operation_id_{};
  std::string attempted_arm_;
  bool start_unresolved_{false};
  CourseView * course_{};
  QLabel * authority_view_{};
  QLabel * mission_view_{};
  QLabel * motion_view_{};
  QLabel * result_view_{};
  QLabel * camera_view_{};
  QLabel * camera_state_{};
  QLabel * assessment_view_{};
  QLabel * operation_view_{};
  QLabel * recorder_view_{};
  QPushButton * arm_{};
  QPushButton * start_{};
  QPushButton * stop_{};
  QPushButton * reset_{};
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  auto qt_args = rclcpp::remove_ros_arguments(argc, argv);
  std::vector<char *> qt_argv;
  for (auto & value : qt_args) {
    qt_argv.push_back(value.data());
  }
  qt_argv.push_back(nullptr);
  int qt_argc = static_cast<int>(qt_args.size());
  QApplication application(qt_argc, qt_argv.data());
  uamc::PracticeView view(std::make_shared<rclcpp::Node>("practice_view"));
  view.show();
  const int status = application.exec();
  rclcpp::shutdown();
  return status;
}
