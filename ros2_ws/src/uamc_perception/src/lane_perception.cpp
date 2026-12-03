#include <algorithm>
#include <cmath>
#include <memory>
#include <optional>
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
#include "uamc_interfaces/msg/lane_observation.hpp"

namespace uamc
{
using CameraInfo = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;
using LaneObservation = uamc_interfaces::msg::LaneObservation;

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
    lane_ = create_publisher<LaneObservation>("/perception/lane", 5);
    camera_info_ = create_subscription<CameraInfo>("/camera/camera_info", rclcpp::SensorDataQoS(),
        [this](CameraInfo::ConstSharedPtr info) {calibration_ = std::move(info);});
    camera_image_ = create_subscription<Image>("/camera/image_raw", rclcpp::SensorDataQoS(),
        [this](Image::ConstSharedPtr image) {process(image);});
  }

private:
  void process(const Image::ConstSharedPtr & image)
  {
    LaneObservation result;
    result.path.header = image->header;
    result.path.header.frame_id = "base_link";
    const auto image_time = rclcpp::Time(image->header.stamp).nanoseconds();
    const auto info_time = calibration_ ? rclcpp::Time(calibration_->header.stamp).nanoseconds() : 0;
    const auto skew = (image_time - info_time) * 1e-9;
    if (!calibration_ || image_time <= 0 || info_time <= 0 ||
      std::abs(skew) > calibration_timeout_ ||
      calibration_->header.frame_id != image->header.frame_id ||
      calibration_->width != image->width || calibration_->height != image->height ||
      !(calibration_->p[0] > 0.0 && calibration_->p[5] > 0.0) ||
      !std::all_of(calibration_->p.begin(), calibration_->p.end(),
        [](double value) {return std::isfinite(value);}) ||
      std::any_of(calibration_->d.begin(), calibration_->d.end(),
        [](double value) {return !std::isfinite(value) || std::abs(value) > 1e-8;}))
    {
      result.reason = "Waiting for matching rectified camera calibration";
    } else {
      try {
        const auto transform = transforms_.lookupTransform(
          image->header.frame_id, "base_link", rclcpp::Time(image->header.stamp));
        tf2::Transform camera_from_body;
        tf2::fromMsg(transform.transform, camera_from_body);
        const auto gray = cv_bridge::toCvShare(image, sensor_msgs::image_encodings::MONO8);
        const auto centers = paired_centers(gray->image, *calibration_, camera_from_body);
        result.valid = fit_reference(centers, result.path);
        result.reason = result.valid ? "Paired white lane markings" : "Insufficient paired lane markings";
      } catch (const tf2::TransformException &) {
        result.reason = "Camera optical transform unavailable at acquisition time";
      } catch (const cv_bridge::Exception &) {
        result.reason = "Camera image conversion failed";
      }
    }
    lane_->publish(result);
  }

  std::vector<double> stripe_centers(
    const cv::Mat & gray, const CameraInfo & calibration, const tf2::Transform & camera_from_body,
    double forward) const
  {
    std::vector<double> bright_centers;
    std::optional<double> start;
    const auto & p = calibration.p;
    for (double left = -LATERAL_LIMIT; left <= LATERAL_LIMIT; left += LATERAL_STEP) {
      const auto camera = camera_from_body * tf2::Vector3(forward, left, -rear_axle_height_);
      bool bright = false;
      if (camera.z() > 0.01) {
        const int col = static_cast<int>(std::lround(p[0] * camera.x() / camera.z() + p[2]));
        const int row = static_cast<int>(std::lround(p[5] * camera.y() / camera.z() + p[6]));
        bright = col >= 0 && col < gray.cols && row >= 0 && row < gray.rows &&
          gray.at<uint8_t>(row, col) >= minimum_brightness_;
      }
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
    const cv::Mat & gray, const CameraInfo & calibration,
    const tf2::Transform & camera_from_body) const
  {
    std::vector<cv::Point2d> centers;
    double expected_center = 0.0;
    for (double forward = NEAR_ROW; forward <= FAR_ROW; forward += GROUND_ROW_STEP) {
      const auto stripes = stripe_centers(gray, calibration, camera_from_body, forward);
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
  rclcpp::Subscription<CameraInfo>::SharedPtr camera_info_;
  rclcpp::Subscription<Image>::SharedPtr camera_image_;
  rclcpp::Publisher<LaneObservation>::SharedPtr lane_;
};
}  // namespace uamc

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<uamc::LanePerception>());
  rclcpp::shutdown();
  return 0;
}
