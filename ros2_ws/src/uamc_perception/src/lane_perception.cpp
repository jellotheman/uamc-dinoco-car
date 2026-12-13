#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "cv_bridge/cv_bridge.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"
#include "opencv2/core.hpp"
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/image_encodings.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2/exceptions.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_interfaces/msg/course_features.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/lane_observation.hpp"

#include "camera_model.hpp"
#include "course_observations.hpp"
#include "landmark_events.hpp"
#include "route_binding.hpp"

namespace uamc
{
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;
using CourseFeatures = uamc_interfaces::msg::CourseFeatures;
using LaneObservation = uamc_interfaces::msg::LaneObservation;
using LandmarkEvent = uamc_interfaces::msg::LandmarkEvent;

constexpr double GROUND_ROW_STEP = 0.025;
constexpr double LATERAL_STEP = 0.005;
constexpr double NEAR_ROW = 0.35;
constexpr double FAR_ROW = 1.00;
constexpr double MAX_NEAREST_PAIR = 0.65;
constexpr double LATERAL_LIMIT = 0.65;

class LanePerception : public rclcpp::Node
{
public:
  LanePerception()
  : Node("lane_perception"), transforms_(get_clock()), listener_(transforms_)
  {
    calibration_timeout_ = declare_parameter("sensor_timeout_s", 0.35);
    rear_axle_height_ = declare_parameter("rear_axle_height", 0.045);
    lane_width_ = declare_parameter("paint_center_spacing_m", 0.37);
    minimum_brightness_ = declare_parameter("lane_min_brightness", 145);
    const bool observing_marks = declare_parameter("observe_course_marks", false);
    if (observing_marks) {
      // The paint of the stop line and the crosswalk: "colour" (the rehearsal paint) or "white"
      // (D6, the competition paint, and the car's). There is NO default (T8f-a): the colour
      // detector sees nothing on white paint, so every launch that turns marks on says which
      // paint it means (the sim from the Basic scene's `marks`, the car from its profile).
      const auto paint = declare_parameter<std::string>("course_mark_paint");
      if (paint != "colour" && paint != "white") {
        throw std::runtime_error("course_mark_paint must be colour or white, not '" + paint + "'");
      }
      mark_options_.paint = paint == "white" ? MarkPaint::White : MarkPaint::Colour;
      mark_options_.white_min_level = minimum_brightness_;
      if (mark_options_.paint == MarkPaint::White) {
        // White paint is confirmed over frames (a glare frame must not latch the mission); the
        // colour paint is reported frame by frame as before.
        const int window = static_cast<int>(declare_parameter("course_mark_vote_window", 5));
        const int required = static_cast<int>(declare_parameter("course_mark_vote_required", 3));
        confirmation_ = std::make_unique<MarkConfirmation>(observation::VoteRule{window, required});
      }
      features_ = create_publisher<CourseFeatures>("/perception/course_features", 5);
      // Off by default: in a course session the truth observer already publishes the landmark
      // events the matcher snaps to, and two publishers would feed it the same crossing twice.
      if (declare_parameter("publish_landmarks", false)) {
        landmarks_ = create_publisher<LandmarkEvent>("/perception/landmarks", 20);
        binding_ = std::make_unique<RouteBinding>(*this);
      }
    }
    lane_ = create_publisher<LaneObservation>("/perception/lane", 5);
    camera_info_ = create_subscription<CameraInfo>("/camera/camera_info", rclcpp::SensorDataQoS(),
        [this](CameraInfo::ConstSharedPtr info) {
          camera_ = read_camera_calibration(*info);
          calibration_ = std::move(info);
        });
    auto image_qos = rclcpp::SensorDataQoS();
    if (declare_parameter("reliable_camera_images", false)) {
      // Keep the newest frame if the subscriber falls behind.
      image_qos.keep_last(1).reliable();
    }
    camera_image_ = create_subscription<Image>("/camera/image_raw", image_qos,
        [this](Image::ConstSharedPtr image) {process(image);});
  }

private:
  void process(const Image::ConstSharedPtr & image)
  {
    LaneObservation result;
    result.path.header = image->header;
    result.path.header.frame_id = "base_link";
    CourseFeatures features;
    features.header = result.path.header;
    const auto image_time = rclcpp::Time(image->header.stamp).nanoseconds();
    const auto info_time = calibration_ ? rclcpp::Time(calibration_->header.stamp).nanoseconds() : 0;
    const auto skew = (image_time - info_time) * 1e-9;
    if (!calibration_ || image_time <= 0 || info_time <= 0 ||
      std::abs(skew) > calibration_timeout_ ||
      calibration_->header.frame_id != image->header.frame_id ||
      calibration_->width != image->width || calibration_->height != image->height)
    {
      result.reason = "Waiting for matching camera calibration";
    } else if (!camera_.calibration) {
      result.reason = camera_.reason;
    } else {
      try {
        const auto transform = transforms_.lookupTransform(
          image->header.frame_id, "base_link", rclcpp::Time(image->header.stamp));
        tf2::Transform camera_from_body;
        tf2::fromMsg(transform.transform, camera_from_body);
        const auto gray = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::MONO8);
        const auto & model = *camera_.calibration;
        const GroundProjection projection{
          camera_from_body, model.fx, model.fy, model.cx, model.cy, rear_axle_height_,
          model.distortion};
        const auto centers = paired_centers(gray->image, projection);
        result.valid = fit_reference(centers, result.path);
        result.reason = result.valid ? "Paired white lane markings" : "Insufficient paired lane markings";
        if (features_) {
          observe_features(image, projection, features);
        }
      } catch (const tf2::TransformException &) {
        result.reason = "Camera optical transform unavailable at acquisition time";
      } catch (const cv_bridge::Exception &) {
        result.reason = "Camera image conversion failed";
      }
    }
    lane_->publish(result);
    if (features_) {
      if (features.reason.empty()) {
        features.reason = result.reason;
      }
      features_->publish(features);
    }
  }

  void observe_features(
    const Image::ConstSharedPtr & image, const GroundProjection & projection,
    CourseFeatures & message) const
  {
    if (!sensor_msgs::image_encodings::isColor(image->encoding)) {
      message.reason = "Course marking view requires a color image";
      return;
    }
    try {
      const auto color = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::BGR8);
      auto marks = observe_course_markings(color->image, projection, mark_options_);
      if (confirmation_) {
        marks = confirmation_->confirm(marks);
      }
      message.valid = marks.valid;
      message.stop_line_observed = marks.stop_line.observed;
      message.stop_line_distance_m = marks.stop_line.distance_m;
      message.stop_line_lateral_m = marks.stop_line.lateral_m;
      message.stop_line_yaw_rad = marks.stop_line.yaw_rad;
      message.crosswalk_observed = marks.crosswalk.observed;
      message.crosswalk_distance_m = marks.crosswalk.distance_m;
      message.crosswalk_lateral_m = marks.crosswalk.lateral_m;
      message.crosswalk_yaw_rad = marks.crosswalk.yaw_rad;
      message.finish_observed = marks.finish.observed;
      message.finish_distance_m = marks.finish.distance_m;
      message.finish_lateral_m = marks.finish.lateral_m;
      message.finish_yaw_rad = marks.finish.yaw_rad;
      message.reason = marks.valid ? "Course marking view available" : "Course marking view unavailable";
      if (landmarks_) {
        const auto route_s = binding_->route_s(rclcpp::Time(image->header.stamp));
        for (const auto & event : landmark_events(
            marks, message.header, LandmarkContext{binding_->binder(), route_s}))
        {
          landmarks_->publish(event);
        }
      }
    } catch (const cv_bridge::Exception &) {
      message.reason = "Course marking color conversion failed";
    }
  }

  std::vector<double> stripe_centers(
    const cv::Mat & gray, const GroundProjection & projection, double forward) const
  {
    std::vector<double> bright_centers;
    std::optional<double> start;
    for (double left = -LATERAL_LIMIT; left <= LATERAL_LIMIT; left += LATERAL_STEP) {
      const auto pixel = projection.pixel(gray, forward, left);
      const bool bright = pixel && gray.at<uint8_t>(*pixel) >= minimum_brightness_;
      if (bright && !start) {
        start = left;
      } else if (!bright && start) {
        const double width = left - *start;
        if (width >= 0.009 && width <= 0.060) {
          bright_centers.push_back((*start + left - LATERAL_STEP) / 2.0);
        }
        start.reset();
      }
    }
    return bright_centers;
  }

  std::vector<cv::Point2d> paired_centers(
    const cv::Mat & gray, const GroundProjection & projection) const
  {
    std::vector<cv::Point2d> centers;
    double expected_center = 0.0;
    for (int row = 0; NEAR_ROW + row * GROUND_ROW_STEP <= FAR_ROW; ++row) {
      const double forward = NEAR_ROW + row * GROUND_ROW_STEP;
      const auto stripes = stripe_centers(gray, projection, forward);
      double best_cost = 0.16;
      std::optional<double> best_center;
      for (auto right = stripes.begin(); right != stripes.end(); ++right) {
        for (auto left = right + 1; left != stripes.end(); ++left) {
          const double width = *left - *right;
          const double center = (*left + *right) / 2.0;
          if (width < lane_width_ - 0.075 || width > lane_width_ + 0.14 ||
            std::abs(center - expected_center) > (centers.empty() ? 0.24 : 0.07))
          {
            continue;
          }
          const double cost = std::abs(width - lane_width_) +
            0.6 * std::abs(center - expected_center);
          if (cost < best_cost) {
            best_cost = cost;
            best_center = center;
          }
        }
      }
      if (best_center) {
        centers.emplace_back(forward, *best_center);
        expected_center = *best_center;
      } else if (!centers.empty() && forward - centers.back().x > 0.101) {
        break;
      }
    }
    return centers;
  }

  bool fit_reference(const std::vector<cv::Point2d> & centers, nav_msgs::msg::Path & path)
  {
    if (centers.size() < 9 || centers.front().x > MAX_NEAREST_PAIR ||
      centers.back().x - centers.front().x < 0.24)
    {
      return false;
    }
    cv::Mat basis(centers.size(), 3, CV_64F);
    cv::Mat center(centers.size(), 1, CV_64F);
    for (size_t i = 0; i < centers.size(); ++i) {
      const double x = centers[i].x - centers.front().x;
      basis.at<double>(i, 0) = 1.0;
      basis.at<double>(i, 1) = x;
      basis.at<double>(i, 2) = x * x;
      center.at<double>(i) = centers[i].y;
    }
    cv::Mat fit;
    if (!cv::solve(basis, center, fit, cv::DECOMP_QR) ||
      cv::norm(basis * fit - center, cv::NORM_INF) > 0.035)
    {
      return false;
    }
    for (const auto & point : centers) {
      const double x = point.x - centers.front().x;
      geometry_msgs::msg::PoseStamped sample;
      sample.header = path.header;
      sample.pose.position.x = point.x;
      sample.pose.position.y = fit.at<double>(0) + x * (fit.at<double>(1) + x * fit.at<double>(2));
      sample.pose.position.z = -rear_axle_height_;
      sample.pose.orientation.w = 1.0;
      path.poses.push_back(sample);
    }
    return true;
  }

  double calibration_timeout_{};
  double rear_axle_height_{};
  double lane_width_{};
  int minimum_brightness_{};
  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  CameraInfo::ConstSharedPtr calibration_;
  CameraCalibrationResult camera_;
  rclcpp::Subscription<CameraInfo>::SharedPtr camera_info_;
  rclcpp::Subscription<Image>::SharedPtr camera_image_;
  rclcpp::Publisher<LaneObservation>::SharedPtr lane_;
  rclcpp::Publisher<CourseFeatures>::SharedPtr features_;
  rclcpp::Publisher<LandmarkEvent>::SharedPtr landmarks_;
  std::unique_ptr<RouteBinding> binding_;
  std::unique_ptr<MarkConfirmation> confirmation_;
  MarkOptions mark_options_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::LanePerception>());
  rclcpp::shutdown();
  return 0;
}
