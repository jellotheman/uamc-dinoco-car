#pragma once

#include <memory>
#include <string>

#include "geometry_msgs/msg/transform_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_localization/route_localizer.hpp"

namespace uamc_localization
{

/// Course matcher (D3): estimates where the car is on the course's route and publishes it as
/// `RouteProgress` and as the `map` -> `odom` transform. It consumes odometry and landmark
/// events from any source and makes no behaviour decisions.
class CourseMatcher : public rclcpp::Node
{
public:
  explicit CourseMatcher(const rclcpp::NodeOptions & options = rclcpp::NodeOptions());

  /// Test access to the estimator.
  const RouteLocalizer & localizer() const {return *localizer_;}

private:
  void on_odometry(const nav_msgs::msg::Odometry & message);
  void on_landmark(const uamc_interfaces::msg::LandmarkEvent & message);
  uamc_interfaces::msg::RouteProgress progress_message(const Progress & progress) const;

  std::shared_ptr<const uamc_course::CourseSnapshot> course_;
  std::unique_ptr<RouteLocalizer> localizer_;
  std::string course_revision_;
  std::string route_id_;
  std::string start_id_;
  std::string start_problem_;
  bool publish_tf_ = true;
  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odometry_sub_;
  rclcpp::Subscription<uamc_interfaces::msg::LandmarkEvent>::SharedPtr landmark_sub_;
  rclcpp::Publisher<uamc_interfaces::msg::RouteProgress>::SharedPtr progress_pub_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_;
};

}  // namespace uamc_localization
