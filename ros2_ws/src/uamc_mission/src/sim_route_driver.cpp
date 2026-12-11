// SIMULATION ONLY: drives the car along the course's reference route for the course matcher's
// sim check (T5). See RouteDriver for what it is not. Refuses to start unless the session file
// says "Simulation".
#include <chrono>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uamc_assessment/angle.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_mission/route_driver.hpp"
#include "uamc_tracking/tracker.hpp"

namespace
{
using namespace std::chrono_literals;

class SimRouteDriver : public rclcpp::Node
{
public:
  SimRouteDriver()
  : Node("sim_route_driver")
  {
    const auto text = [this](const char * name, const std::string & fallback = "") {
        return declare_parameter<std::string>(name, fallback);
      };
    const std::string session = text("session_file");
    try {
      const YAML::Node root = YAML::LoadFile(session);
      if (!root["environment"] || root["environment"].as<std::string>() != "Simulation") {
        throw std::runtime_error("the session is not a Simulation session");
      }
    } catch (const std::exception & error) {
      throw std::runtime_error(std::string("sim route driver refuses to start: ") + error.what());
    }
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("sim route driver refuses to start: it needs use_sim_time");
    }
    const auto course = uamc_course::CourseSnapshot::build(
      uamc_course::load_graphml_file(text("graph_file")), uamc_course::load_overlay_file(text("overlay_file")));
    const auto path = uamc_course::plan_route_reference(
      *course, text("route_start_id"), declare_parameter("route_via", std::vector<std::string>{}),
      text("route_to"));
    uamc::TrackerConfig tracker;
    tracker.name = "route";
    tracker.wheelbase_m = declare_parameter("wheelbase", 0.232);
    tracker.lookahead_m = declare_parameter("lookahead_m", 0.50);
    tracker.max_steering_rad = declare_parameter("max_steering", 0.50);
    tracker.max_reference_age_s = declare_parameter("max_reference_age_s", 0.5);
    tracker.parameters_file = text("tracker_parameters_file");
    wheelbase_ = tracker.wheelbase_m;
    uamc::RouteDriverConfig config;
    config.cruise_mps = declare_parameter("cruise_mps", config.cruise_mps);
    config.max_reference_age_s = tracker.max_reference_age_s;
    start_delay_ = declare_parameter("start_delay_s", 3.0);
    driver_ = std::make_unique<uamc::RouteDriver>(
      path, uamc::load_tracker(text("tracker_class", "uamc_tracking/PurePursuitTracker"), tracker), config);

    cmd_ = create_publisher<geometry_msgs::msg::Twist>("/sim/cmd_vel", 1);
    truth_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/sim/truth", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {truth_ = *m;});
    odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/odometry/filtered", rclcpp::SensorDataQoS(),
      [this](nav_msgs::msg::Odometry::ConstSharedPtr m) {odom_ = *m;});
    timer_ = create_wall_timer(20ms, [this]() {tick();});
    RCLCPP_WARN(
      get_logger(), "SIMULATION ONLY route driver: steers from /sim/truth along %.1f m of route, no authority",
      path->length());
  }

private:
  static uamc::PlanarPose pose_of(const geometry_msgs::msg::Pose & p)
  {
    return {p.position.x, p.position.y,
      uamc_assessment::yaw_from_quaternion(p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w)};
  }

  void tick()
  {
    const auto now = get_clock()->now();
    if (!truth_ || !odom_) {return;}
    if (!first_) {first_ = now;}
    geometry_msgs::msg::Twist twist;
    if ((now - *first_).seconds() >= start_delay_) {
      const auto command = driver_->step(
        pose_of(truth_->pose), pose_of(odom_->pose.pose), odom_->twist.twist.linear.x,
        odom_->twist.twist.angular.z, now.nanoseconds());
      if (command.finished && !finished_) {
        finished_ = true;
        RCLCPP_INFO(get_logger(), "Route finished at s = %.2f m", driver_->s());
      } else if (!command.finished && command.speed_mps == 0.0 && now - last_note_ > 2s) {
        last_note_ = now;
        RCLCPP_INFO(get_logger(), "Waiting: %s", command.note.c_str());
      }
      twist.linear.x = command.speed_mps;
      twist.angular.z = command.speed_mps * std::tan(command.steering_rad) / wheelbase_;
    }
    cmd_->publish(twist);
  }

  std::unique_ptr<uamc::RouteDriver> driver_;
  double wheelbase_{0.232};
  double start_delay_{3.0};
  bool finished_{false};
  std::optional<rclcpp::Time> first_;
  rclcpp::Time last_note_{0, 0, RCL_ROS_TIME};
  std::optional<geometry_msgs::msg::PoseStamped> truth_;
  std::optional<nav_msgs::msg::Odometry> odom_;
  rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr truth_sub_;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::TimerBase::SharedPtr timer_;
};
}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  try {
    rclcpp::spin(std::make_shared<SimRouteDriver>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("sim_route_driver"), "%s", error.what());
    rclcpp::shutdown();
    return 1;
  }
  rclcpp::shutdown();
  return 0;
}
