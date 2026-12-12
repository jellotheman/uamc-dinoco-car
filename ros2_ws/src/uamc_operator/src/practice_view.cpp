#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <map>
#include <memory>
#include <optional>
#include <functional>
#include <string>

#include <QApplication>
#include <QJsonObject>
#include <QFile>
#include <QFrame>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QImage>
#include <QJsonArray>
#include <QJsonDocument>
#include <QLabel>
#include <QPixmap>
#include <QPushButton>
#include <QTimer>
#include <QVBoxLayout>

#include "uamc_assessment/angle.hpp"
#include "course_model.hpp"
#include "course_view.hpp"
#include "display_data.hpp"
#include "operator_state.hpp"
#include "task_display.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_action/rclcpp_action.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_interfaces/action/drive_practice.hpp"
#include "uamc_interfaces/msg/authority_status.hpp"
#include "uamc_interfaces/msg/decision_record.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/task_state.hpp"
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
#include "uamc_task/task_definition.hpp"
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
using TaskState = uamc_interfaces::msg::TaskState;
using Decision = uamc_interfaces::msg::DecisionRecord;
using Progress = uamc_interfaces::msg::RouteProgress;
using Signals = uamc_interfaces::msg::SignalObservation;
using Landmark = uamc_interfaces::msg::LandmarkEvent;

QJsonObject read_settings(const std::string & path)
{
  QFile file(QString::fromStdString(path));
  if (file.open(QIODevice::ReadOnly)) {
    return QJsonDocument::fromJson(file.readAll()).object();
  }
  return {};
}

template<typename Data>
struct Observation
{
  std::shared_ptr<const Data> item;
  SteadyClock::time_point received{};
  int64_t stamp{};

  bool update(std::shared_ptr<const Data> incoming, int64_t time)
  {
    if (!incoming || time <= 0 || (item && time < stamp)) {
      return false;
    }
    if (!item || stamp != time) {
      received = SteadyClock::now();
    }
    stamp = time;
    item = std::move(incoming);
    return true;
  }

  bool update(std::shared_ptr<const Data> incoming, const builtin_interfaces::msg::Time & source)
  {
    return update(std::move(incoming), stamp_to_ns(source));
  }

  bool current(int64_t now) const
  {
    const auto age = now - stamp;
    return item && stamp > 0 && age >= -10000000 && age <= 600000000 &&
      SteadyClock::now() - received <= 900ms;
  }

  Freshness freshness(int64_t now) const
  {
    return !item ? Freshness::Never : (current(now) ? Freshness::Current : Freshness::Stale);
  }
};

QString text(const std::string & value) {return QString::fromStdString(value);}

double heading(const geometry_msgs::msg::Quaternion & q)
{
  return uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w);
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
    // Test hook: save the window as a PNG (and its panel texts beside it) after this many
    // seconds of wall time, then close. Empty (the default) does neither.
    // The environment gives a launch that starts the view a way to set them (UAMC_OPERATOR_SCREENSHOT
    // and UAMC_OPERATOR_SCREENSHOT_AFTER_S).
    const char * from_environment = std::getenv("UAMC_OPERATOR_SCREENSHOT");
    const char * after_environment = std::getenv("UAMC_OPERATOR_SCREENSHOT_AFTER_S");
    screenshot_path_ = node_->declare_parameter(
      "screenshot_path", std::string(from_environment ? from_environment : ""));
    const double screenshot_after_s = node_->declare_parameter(
      "screenshot_after_s", after_environment ? std::atof(after_environment) : 4.0);
    settings_ = read_settings(path);
    const auto scene = settings_.value("scene").toObject();
    course_session_ = scene.contains("course");
    // Every session draws its course from the course view it recorded beside itself; a recording made
    // before that existed (an archived Qualification or Basic run) from its scene's lane segments.
    course_model_ = load_course_view(settings_, path);
    if (!course_model_ && !course_session_ && !settings_.contains("course_view")) {
      course_model_ = legacy_course_model(scene);
    }
    if (course_session_) {
      // The matcher's pose is the `map` frame's: the car's base_link in `map`, from the matcher's
      // map -> odom and the odometry's odom -> base_link, as any other consumer reads it.
      tf_buffer_ = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
      tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
    }
    task_ = settings_.value("task").toString("obstacle_stop").toStdString();
    session_ = settings_.value("session_id").toString().toStdString();
    operator_state_.set_session_id(session_);
    backend_ = settings_.value("backend_session_id").toString().toStdString();
    const auto profile = settings_.value("profile").toObject();
    laser_x_ = profile.value("laser_x").toDouble();
    laser_y_ = profile.value("laser_y").toDouble();
    // A physical session keeps the car's own profile: the LiDAR mount is base_link -> laser_link.
    const auto laser_mount = profile.value("mounts").toObject().value("laser_link").toObject();
    if (!laser_mount.isEmpty()) {
      laser_x_ = laser_mount.value("xyz").toArray().at(0).toDouble();
      laser_y_ = laser_mount.value("xyz").toArray().at(1).toDouble();
      laser_yaw_ = laser_mount.value("rpy").toArray().at(2).toDouble();
    }
    physical_ = settings_.value("environment").toString("Simulation") == "Physical";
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
    if (!screenshot_path_.empty()) {
      QTimer::singleShot(static_cast<int>(screenshot_after_s * 1000.0), this, [this]() {
        refresh();
        grab().save(text(screenshot_path_));
        QFile texts(text(screenshot_path_ + ".json"));
        if (texts.open(QIODevice::WriteOnly)) {
          texts.write(QJsonDocument(panel_texts()).toJson());
        }
        close();
      });
    }
  }

private:
  void build_window()
  {
    // The titles are the task definition's; a recording of a task this build does not know
    // (an older or newer one) shows a generic title.
    const auto * definition = uamc::task::find_task_named(task_);
    const QString task_title = definition ?
      QString::fromStdString(definition->practice_title) : QString("Practice");
    const QString window_title = "UAMC " + task_title;
    const QString setup_summary = definition ?
      QString::fromStdString(definition->setup_summary) : QString("Autonomous practice");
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
      .arg(physical_ ? (replay_ ? "Historical physical" : "Physical")
                     : (replay_ ? "Historical simulation" : "Simulation"),
           setup_summary, profile, scene)
      .arg(spawn.value("x").toDouble(), 0, 'f', 2)
      .arg(spawn.value("y").toDouble(), 0, 'f', 2)
      .arg(spawn.value("yaw").toDouble(), 0, 'f', 2)
      .arg(settings_.value("obstacle").toString()));
    setup->setWordWrap(true);
    if (course_session_) {
      const auto declared = scene_object.value("course").toObject();
      const auto route = declared.value("route").toObject();
      setup->setText(setup->text() + "\n" + (course_model_ ?
        QString("Course %1 (%2 side)  |  route %3 to node %4  |  drawn from the session's course view")
        .arg(declared.value("name").toString(), declared.value("traffic_side").toString(),
          declared.value("start").toObject().value("start").toString(),
          route.value("to").toString()) :
        QString("Course %1: the course view file is not in this recording, so the course is not drawn")
        .arg(declared.value("name").toString())));
    }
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
    course_ = new CourseView(settings_, course_model_, this);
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
    if (course_session_) {
      // Course sessions only; the Qualification and Basic windows are unchanged.
      auto * task_group = new QGroupBox(replay_ ? "Recorded task" : "Task");
      auto * task_layout = new QVBoxLayout(task_group);
      task_view_ = add_label(task_layout);
      decision_view_ = add_label(task_layout);
      progress_view_ = add_label(task_layout);
      signals_view_ = add_label(task_layout);
      landmarks_view_ = add_label(task_layout);
      for (auto * label : {task_view_, decision_view_, progress_view_, signals_view_,
          landmarks_view_})
      {
        QFont small = label->font();
        small.setPointSizeF(small.pointSizeF() * 0.9);
        label->setFont(small);
      }
      details->addWidget(task_group);
      camera_view_->setMinimumSize(280, 140);
    }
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
    resize(1040, course_session_ ? 860 : 700);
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

  template<typename Legacy, typename Current, typename Display, typename Receive>
  void subscribe_versioned(const std::string & topic, const rclcpp::QoS & qos, Receive receive)
  {
    const bool legacy = replay_ && std::find(legacy_replay_topics_.begin(),
      legacy_replay_topics_.end(), topic) != legacy_replay_topics_.end();
    if (legacy) {
      subscribers_.push_back(node_->create_subscription<Legacy>(topic, qos,
        [receive](typename Legacy::ConstSharedPtr item) {
          receive(std::make_shared<const Display>(to_display(*item)));
        }));
    } else {
      subscribers_.push_back(node_->create_subscription<Current>(topic, qos,
        [receive](typename Current::ConstSharedPtr item) {
          receive(std::make_shared<const Display>(to_display(*item)));
        }));
    }
  }

  void connect_sources()
  {
    subscribe_versioned<Authority, uamc_interfaces::msg::AuthorityStatusV2, AuthorityDisplay>(
      "/authority/status", rclcpp::QoS(10),
      [this](std::shared_ptr<const AuthorityDisplay> m) {
        const auto stamp = m->stamp_ns;
        authority_.update(std::move(m), stamp);
      });
    subscribe_versioned<Mission, uamc_interfaces::msg::MissionStatusV2, MissionDisplay>(
      "/mission/status", rclcpp::QoS(10),
      [this](std::shared_ptr<const MissionDisplay> m) {
        const auto stamp = m->stamp_ns;
        mission_.update(std::move(m), stamp);
      });
    subscribe("/feedback/motion", measured_, rclcpp::QoS(10));
    subscribe("/session/recorder", recorder_, rclcpp::QoS(10));
    subscribe("/sim/truth", truth_, rclcpp::SensorDataQoS());
    subscribe("/scan", scan_, rclcpp::SensorDataQoS());
    subscribe_versioned<Stopping, uamc_interfaces::msg::StoppingAssessmentV2, StoppingDisplay>(
      "/perception/stopping", rclcpp::QoS(10),
      [this](std::shared_ptr<const StoppingDisplay> m) {
        const auto stamp = m->stamp_ns;
        stopping_.update(std::move(m), stamp);
      });
    subscribers_.push_back(node_->create_subscription<Lane>("/perception/lane", 5,
      [this](Lane::ConstSharedPtr item) {lane_.update(item, item->path.header.stamp);}));
    subscribe_versioned<DriveRequest, uamc_interfaces::msg::DriveRequestV2, DriveRequestDisplay>(
      replay_ ? "/historical/drive/request" : "/drive/request", rclcpp::QoS(5),
      [this](std::shared_ptr<const DriveRequestDisplay> m) {
        const auto stamp = m->stamp_ns;
        requested_.update(std::move(m), stamp);
      });
    subscribe_versioned<Authorized, uamc_interfaces::msg::AuthorizedDriveV2, AuthorizedDriveDisplay>(
      replay_ ? "/historical/drive/authorized" : "/drive/authorized", rclcpp::QoS(5),
      [this](std::shared_ptr<const AuthorizedDriveDisplay> m) {
        const auto stamp = m->stamp_ns;
        authorized_.update(std::move(m), stamp);
      });
    subscribe_versioned<Mission, uamc_interfaces::msg::MissionStatusV2, MissionDisplay>(
      "/mission/result", rclcpp::QoS(1).transient_local(),
      [this](std::shared_ptr<const MissionDisplay> item) {
        if (accept_mission_result(result_, *item, session_)) {
          result_ = *item;
        }
      });
    if (course_session_) {
      // The Increment 3 topics have one type each; an older recording does not carry them, so
      // their panels read "no data" and nothing else changes.
      subscribe("/mission/task_state", task_state_, rclcpp::QoS(10));
      subscribe("/mission/decision_record", decision_, rclcpp::QoS(10));
      subscribe("/localization/route_progress", progress_, rclcpp::QoS(10));
      subscribe("/perception/signals", signals_, rclcpp::QoS(10));
      subscribers_.push_back(node_->create_subscription<Landmark>("/perception/landmarks",
        rclcpp::QoS(20), [this](Landmark::ConstSharedPtr item) {landmarks_.add(*item);}));
    }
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

  template<typename Service>
  void operate(const typename rclcpp::Client<Service>::SharedPtr & client,
    typename Service::Request::SharedPtr request, const std::string & label, bool direct_stop)
  {
    const bool live = authority_current(node_->now().nanoseconds());
    operator_state_.request_service(
      label, direct_stop, client->service_is_ready(), live, SteadyClock::now(),
      [this, client, request](uint64_t request_id) -> std::function<void()> {
        request->session_id = session_;
        const auto sent = client->async_send_request(
          request, [this, request_id](typename rclcpp::Client<Service>::SharedFuture future) {
            const auto & reply = future.get()->reply;
            operator_state_.on_service_reply(
              request_id, reply.session_id, reply.accepted, reply.reason);
            operation_view_->setText(text(operator_state_.status_text()));
          });
        return [client, id = sent.request_id]() {client->remove_pending_request(id);};
      });
    operation_view_->setText(text(operator_state_.status_text()));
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
    const bool live = authority_current(node_->now().nanoseconds());
    const std::string arm_id = live ? authority_.item->arm_id : std::string{};
    operator_state_.request_start(
      arm_id, live, action_->action_server_is_ready(), SteadyClock::now(),
      [this, arm_id](uint64_t request_id) {
        Run::Goal goal;
        goal.session_id = session_;
        goal.arm_id = arm_id;
        goal.task = task_;
        auto options = rclcpp_action::Client<Run>::SendGoalOptions();
        options.goal_response_callback = [this, request_id](auto handle) {
            operator_state_.on_start_goal_response(request_id, static_cast<bool>(handle));
            operation_view_->setText(text(operator_state_.status_text()));
          };
        action_->async_send_goal(goal, options);
      });
    operation_view_->setText(text(operator_state_.status_text()));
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
          scan.emplace_back(
            laser_x_ + range * std::cos(angle + laser_yaw_),
            laser_y_ + range * std::sin(angle + laser_yaw_));
        }
        angle += data.angle_increment;
      }
    }
    course_->update_observations(car, std::move(lane), std::move(scan));
    if (course_session_) {
      refresh_task(now);
    }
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

  // The car in `map`, drawn only while the matcher has a pose (localised or dead reckoning) and
  // the transform tree has one for base_link.
  std::optional<Pose2d> map_pose(int64_t now) const
  {
    if (!course_model_ || !progress_.current(now)) {
      return std::nullopt;
    }
    const auto & p = *progress_.item;
    if (p.status != Progress::LOCALISED && p.status != Progress::DEAD_RECKONING) {
      return std::nullopt;
    }
    try {
      const auto transform = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
      const auto & q = transform.transform.rotation;
      return Pose2d{transform.transform.translation.x, transform.transform.translation.y,
        uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w)};
    } catch (const tf2::TransformException &) {
      return std::nullopt;
    }
  }

  void refresh_task(int64_t now)
  {
    std::map<std::string, uint8_t> states;
    if (signals_.current(now)) {
      states = signal_states(*signals_.item);
    }
    course_->update_course_state(map_pose(now), std::move(states));
    task_view_->setText(text(task_text(task_state_.item.get(), task_state_.freshness(now))));
    decision_view_->setText(text(decision_text(decision_.item.get(), decision_.freshness(now))));
    progress_view_->setText(text(progress_text(progress_.item.get(), progress_.freshness(now))));
    signals_view_->setText(text(signals_text(signals_.item.get(), signals_.freshness(now), now)));
    landmarks_view_->setText(text(landmarks_.text(now)));
  }

  QJsonObject panel_texts() const
  {
    QJsonObject out;
    for (const auto & [name, label] : {std::pair<const char *, QLabel *>{"task", task_view_}, {"decision", decision_view_}, {"progress", progress_view_},
        {"signals", signals_view_}, {"landmarks", landmarks_view_}, {"mission", mission_view_},
        {"authority", authority_view_}})
    {
      if (label) {
        out.insert(name, label->text());
      }
    }
    out.insert("course_drawn", course_->has_course());
    out.insert("map_pose_drawn", course_->map_pose_drawn());
    out.insert("course_session", course_session_);
    out.insert("title", windowTitle());
    return out;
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
      .arg(current_request ? speed(requested_.item->speed_mps) : "unknown",
        current_command ? speed(authorized_.item->speed_mps) : "unknown",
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
    std::optional<AuthorityDisplay> live_authority_snapshot;
    if (live_authority) {
      live_authority_snapshot = *authority_.item;
    }
    operator_state_.tick(SteadyClock::now(), live_authority_snapshot, result_);
    operation_view_->setText(text(operator_state_.status_text()));
    const auto button_states = operator_state_.buttons(live_authority_snapshot);
    arm_->setEnabled(button_states.arm);
    start_->setEnabled(button_states.start);
    stop_->setEnabled(button_states.stop);
    reset_->setEnabled(button_states.reset);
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
  double laser_yaw_{};
  bool physical_{false};
  Observation<AuthorityDisplay> authority_;
  Observation<MissionDisplay> mission_;
  Observation<Motion> measured_;
  Observation<DriveRequestDisplay> requested_;
  Observation<AuthorizedDriveDisplay> authorized_;
  Observation<Recorder> recorder_;
  Observation<Truth> truth_;
  Observation<Image> camera_;
  Observation<Scan> scan_;
  Observation<Lane> lane_;
  Observation<StoppingDisplay> stopping_;
  Observation<TaskState> task_state_;
  Observation<Decision> decision_;
  Observation<Progress> progress_;
  Observation<Signals> signals_;
  LandmarkLog landmarks_;
  bool course_session_{false};
  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::unique_ptr<tf2_ros::TransformListener> tf_listener_;
  std::optional<CourseModel> course_model_;
  std::string screenshot_path_;
  std::optional<MissionDisplay> result_;
  QImage camera_image_;
  std::vector<rclcpp::SubscriptionBase::SharedPtr> subscribers_;
  rclcpp::Client<Arm>::SharedPtr arm_client_;
  rclcpp::Client<Reset>::SharedPtr reset_client_;
  rclcpp::Client<Stop>::SharedPtr stop_client_;
  rclcpp_action::Client<Run>::SharedPtr action_;
  std::vector<std::string> legacy_replay_topics_;
  OperatorState operator_state_;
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
  QLabel * task_view_{};
  QLabel * decision_view_{};
  QLabel * progress_view_{};
  QLabel * signals_view_{};
  QLabel * landmarks_view_{};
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
