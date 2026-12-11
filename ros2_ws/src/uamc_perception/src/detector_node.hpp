// The 2-D detector node (T8a, D5): latest camera frame in, vision_msgs/Detection2DArray out with
// the image's own header. The model is configuration (paths, class list, input size); with no
// usable model the node says why and publishes nothing.
#pragma once

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <functional>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/image.hpp"
#include "vision_msgs/msg/detection2_d_array.hpp"

#include "yolox_detector.hpp"

namespace uamc::detection
{

/// Everything the model backend is built from; filled from node parameters.
struct BackendConfig
{
  std::string param_path;
  std::string bin_path;
  std::string input_name;
  std::string output_name;
  int num_threads = 2;
  bool rgb_input = false;
  std::vector<double> mean;  ///< empty or three values
  std::vector<double> norm;  ///< empty or three values
};

/// Builds the backend, or returns null with the reason in `error` (no NCNN in this build, a
/// missing file). The default factory builds NCNN when this package was built with it.
using BackendFactory =
  std::function<std::unique_ptr<InferenceBackend>(const BackendConfig &, std::string & error)>;

BackendFactory default_backend_factory();

struct DetectorStats
{
  uint64_t frames_received = 0;
  uint64_t frames_dropped = 0;  ///< replaced by a newer frame before they were taken
  uint64_t frames_processed = 0;
  uint64_t frames_rejected = 0;  ///< unusable stamp or image
  uint64_t failures = 0;
  double last_inference_ms = 0;
  double mean_inference_ms = 0;
};

class DetectorNode : public rclcpp::Node
{
public:
  explicit DetectorNode(const rclcpp::NodeOptions & options);
  DetectorNode(const rclcpp::NodeOptions & options, BackendFactory factory);
  ~DetectorNode() override;

  /// True when a model is loaded; false means the node is idle and publishes nothing.
  bool active() const {return active_;}
  DetectorStats stats() const;

private:
  void configure(const BackendFactory & factory);
  void on_image(sensor_msgs::msg::Image::UniquePtr image);
  void work();
  void process(const sensor_msgs::msg::Image & image);

  std::unique_ptr<YoloxDetector> detector_;
  std::vector<std::string> class_names_;
  bool active_ = false;
  std::chrono::steady_clock::duration period_{};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr subscription_;
  rclcpp::Publisher<vision_msgs::msg::Detection2DArray>::SharedPtr publisher_;

  mutable std::mutex mutex_;
  std::condition_variable wake_;
  sensor_msgs::msg::Image::UniquePtr latest_;
  bool stop_ = false;
  DetectorStats stats_;
  std::chrono::steady_clock::time_point last_report_ = std::chrono::steady_clock::now();
  std::thread worker_;
};

}  // namespace uamc::detection
