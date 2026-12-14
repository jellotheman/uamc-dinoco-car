// The observation node (T8b, D5): the detector's boxes in, typed team observations out
// (SignObservation, SignalObservation, ObjectObservation, source camera). It votes across frames,
// places things by known size or by the LiDAR, reads light state from the housing crop, and binds
// a confirmed sign or light to the next matching overlay landmark on the route. Consumers read
// ObservationMeta and never branch on the source.
#pragma once

#include <deque>
#include <memory>
#include <optional>
#include <string>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/camera_info.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"
#include "uamc_interfaces/msg/authority_status_v2.hpp"
#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_interfaces/msg/object_observation.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/sign_observation.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "landmark_events.hpp"
#include "route_binding.hpp"
#include "route_occupancy.hpp"
#include "observation_pipeline.hpp"

namespace uamc::observation
{

class ObservationNode : public rclcpp::Node
{
public:
  explicit ObservationNode(const rclcpp::NodeOptions & options);

  /// Detection messages turned into observations so far (for the tests).
  uint64_t frames_processed() const {return frames_processed_;}
  /// Detections whose image was no longer (or not yet) buffered (for the tests).
  uint64_t missed_images() const {return missed_images_;}

private:
  void on_detections(vision_msgs::msg::Detection2DArray::ConstSharedPtr detections);
  void publish_landmarks(const std_msgs::msg::Header & header, const FrameInput & frame,
    const FrameResult & result, bool matched_image_frame);
  std::optional<CameraGeometry> camera_for(const sensor_msgs::msg::Image & image) const;
  std::optional<std::vector<BodyPoint>> scan_near(const rclcpp::Time & stamp);
  void on_scan(sensor_msgs::msg::LaserScan::ConstSharedPtr scan);
  std::optional<tf2::Transform> at(const std::string & target, const std::string & source,
    const builtin_interfaces::msg::Time & stamp);
  void publish_bays();
  void publish_zones(const std_msgs::msg::Header & header, const FrameInput & frame,
    const FrameResult & result, bool image_valid, bool scan_aligned);
  void report(const rclcpp::Time & now);

  PipelineConfig config_;
  std::unique_ptr<ObservationPipeline> pipeline_;

  tf2_ros::Buffer transforms_;
  tf2_ros::TransformListener listener_;
  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  CameraCalibrationResult calibration_;
  std::deque<sensor_msgs::msg::Image::ConstSharedPtr> images_;
  double image_buffer_s_ = 1.0;  ///< images kept this long (by stamp) to find a detection's image
  size_t image_buffer_max_ = 150;
  sensor_msgs::msg::LaserScan::ConstSharedPtr scan_;
  bool scan_usable_ = false;
  sensor_msgs::msg::LaserScan::ConstSharedPtr pending_bays_;
  rclcpp::Publisher<uamc_interfaces::msg::ZoneObservation>::SharedPtr zones_pub_;
  rclcpp::Publisher<uamc_interfaces::msg::BayObservation>::SharedPtr bays_pub_;
  rclcpp::TimerBase::SharedPtr bay_retry_;
  std::unique_ptr<RouteOccupancy> occupancy_;
  double scan_max_skew_s_ = 0.2;
  double max_gap_s_ = 1.0;
  std::optional<rclcpp::Time> last_stamp_;

  std::unique_ptr<RouteBinding> binding_;
  double bind_ahead_m_ = 3.0;
  double bind_behind_m_ = 0.5;

  double rear_axle_height_m_ = 0.052;
  std::string previous_bay_fit_;
  std::string landmark_arm_id_;
  std::optional<rclcpp::Time> arm_stamp_;
  std::optional<rclcpp::Time> last_landmark_stamp_;
  std::unique_ptr<FrameVoter> landmark_sign_votes_;
  rclcpp::Subscription<uamc_interfaces::msg::AuthorityStatusV2>::SharedPtr authority_sub_;
  rclcpp::Publisher<uamc_interfaces::msg::LandmarkEvent>::SharedPtr landmarks_pub_;

  rclcpp::Subscription<vision_msgs::msg::Detection2DArray>::SharedPtr detections_sub_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr info_sub_;
  rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
  rclcpp::Publisher<uamc_interfaces::msg::SignObservation>::SharedPtr signs_pub_;
  rclcpp::Publisher<uamc_interfaces::msg::SignalObservation>::SharedPtr signals_pub_;
  rclcpp::Publisher<uamc_interfaces::msg::ObjectObservation>::SharedPtr objects_pub_;
  rclcpp::TimerBase::SharedPtr watchdog_;

  uint64_t frames_processed_ = 0;
  uint64_t frames_since_report_ = 0;
  uint64_t unplaced_since_report_ = 0;
  uint64_t missed_images_ = 0;
  uint64_t missed_since_report_ = 0;
  rclcpp::Time last_report_;
  bool saw_detections_ = false;
};

}  // namespace uamc::observation
