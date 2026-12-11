#include "detector_node.hpp"

#include <algorithm>
#include <cmath>
#include <fstream>
#include <numeric>
#include <utility>

#include "cv_bridge/cv_bridge.hpp"
#include "rclcpp_components/register_node_macro.hpp"
#include "sensor_msgs/image_encodings.hpp"

#ifdef UAMC_HAVE_NCNN
#include "ncnn_backend.hpp"
#endif

namespace uamc::detection
{

BackendFactory default_backend_factory()
{
#ifdef UAMC_HAVE_NCNN
  return [](const BackendConfig & config, std::string & error) -> std::unique_ptr<InferenceBackend> {
           NcnnConfig ncnn;
           ncnn.param_path = config.param_path;
           ncnn.bin_path = config.bin_path;
           ncnn.input_name = config.input_name;
           ncnn.output_name = config.output_name;
           ncnn.num_threads = config.num_threads;
           ncnn.rgb_input = config.rgb_input;
           for (size_t i = 0; i < 3 && i < config.mean.size(); ++i) {
             ncnn.mean[i] = static_cast<float>(config.mean[i]);
           }
           for (size_t i = 0; i < 3 && i < config.norm.size(); ++i) {
             ncnn.norm[i] = static_cast<float>(config.norm[i]);
           }
           return NcnnBackend::load(ncnn, error);
         };
#else
  return [](const BackendConfig &, std::string & error) -> std::unique_ptr<InferenceBackend> {
           error = "this build has no NCNN backend (NCNN was not found when uamc_perception was "
             "built; see the package README)";
           return nullptr;
         };
#endif
}

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options)
: DetectorNode(options, default_backend_factory()) {}

DetectorNode::DetectorNode(const rclcpp::NodeOptions & options, BackendFactory factory)
: rclcpp::Node("object_detector", options)
{
  configure(factory);
}

DetectorNode::~DetectorNode()
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    stop_ = true;
  }
  wake_.notify_all();
  if (worker_.joinable()) {worker_.join();}
}

DetectorStats DetectorNode::stats() const
{
  std::lock_guard<std::mutex> lock(mutex_);
  return stats_;
}

void DetectorNode::configure(const BackendFactory & factory)
{
  const auto image_topic = declare_parameter<std::string>("image_topic", "/camera/image_raw");
  const auto output_topic = declare_parameter<std::string>("detections_topic", "/perception/detections");
  BackendConfig backend;
  backend.param_path = declare_parameter<std::string>("model_param", "");
  backend.bin_path = declare_parameter<std::string>("model_bin", "");
  backend.input_name = declare_parameter<std::string>("input_name", "in0");
  backend.output_name = declare_parameter<std::string>("output_name", "out0");
  backend.num_threads = static_cast<int>(declare_parameter<int64_t>("num_threads", 2));
  backend.rgb_input = declare_parameter<bool>("rgb_input", false);
  backend.mean = declare_parameter<std::vector<double>>("mean", std::vector<double>{});
  backend.norm = declare_parameter<std::vector<double>>("norm", std::vector<double>{});
  const auto class_file = declare_parameter<std::string>("class_names_file", "");
  YoloxOptions yolox;
  yolox.input.width = static_cast<int>(declare_parameter<int64_t>("input_width", 416));
  yolox.input.height = static_cast<int>(declare_parameter<int64_t>("input_height", 320));
  const auto strides = declare_parameter<std::vector<int64_t>>("strides", std::vector<int64_t>{8, 16, 32});
  yolox.strides.assign(strides.begin(), strides.end());
  yolox.score_threshold = static_cast<float>(declare_parameter<double>("score_threshold", 0.4));
  yolox.nms_threshold = static_cast<float>(declare_parameter<double>("nms_threshold", 0.45));
  yolox.max_detections = static_cast<size_t>(declare_parameter<int64_t>("max_detections", 50));
  const double rate_hz = declare_parameter<double>("rate_hz", 7.0);

  // A detector without a usable model is idle, never a crash: the launch goes on without it.
  const auto idle = [this](const std::string & why) {
      RCLCPP_ERROR(get_logger(), "Detector idle, nothing will be published: %s", why.c_str());
    };
  if (!(rate_hz > 0.0) || !std::isfinite(rate_hz)) {
    idle("rate_hz must be positive");
    return;
  }
  period_ = std::chrono::duration_cast<std::chrono::steady_clock::duration>(
    std::chrono::duration<double>(1.0 / rate_hz));
  if (backend.param_path.empty() || backend.bin_path.empty()) {
    idle("no model configured (set model_param and model_bin)");
    return;
  }
  if (class_file.empty()) {
    idle("no class list configured (set class_names_file)");
    return;
  }
  std::ifstream classes(class_file);
  if (!classes) {
    idle("class list not readable: '" + class_file + "'");
    return;
  }
  try {
    class_names_ = parse_class_names(classes);
  } catch (const std::exception & e) {
    idle(std::string("class list ") + class_file + ": " + e.what());
    return;
  }
  if (class_names_.empty()) {
    idle("class list '" + class_file + "' is empty");
    return;
  }
  yolox.num_classes = static_cast<int>(class_names_.size());
  if (yolox.input.width <= 0 || yolox.input.height <= 0 || yolox.strides.empty() ||
    backend.num_threads < 1 ||
    (!backend.mean.empty() && backend.mean.size() != 3) ||
    (!backend.norm.empty() && backend.norm.size() != 3))
  {
    idle("invalid input size, strides, num_threads, mean or norm");
    return;
  }
  std::string error;
  std::unique_ptr<InferenceBackend> model;
  try {
    model = factory(backend, error);
  } catch (const std::exception & e) {
    error = e.what();
  }
  if (!model) {
    idle(error.empty() ? "model backend failed to load" : error);
    return;
  }
  detector_ = std::make_unique<YoloxDetector>(std::move(model), yolox);

  publisher_ = create_publisher<vision_msgs::msg::Detection2DArray>(output_topic, rclcpp::QoS(5));
  subscription_ = create_subscription<sensor_msgs::msg::Image>(
    image_topic, rclcpp::SensorDataQoS().keep_last(1),
    [this](sensor_msgs::msg::Image::UniquePtr image) {on_image(std::move(image));});
  active_ = true;
  worker_ = std::thread([this] {work();});
  RCLCPP_INFO(
    get_logger(), "Detector on %s -> %s: %zu classes, input %dx%d, %.1f Hz, %d threads, model %s",
    image_topic.c_str(), output_topic.c_str(), class_names_.size(), yolox.input.width,
    yolox.input.height, rate_hz, backend.num_threads, backend.param_path.c_str());
}

void DetectorNode::on_image(sensor_msgs::msg::Image::UniquePtr image)
{
  {
    std::lock_guard<std::mutex> lock(mutex_);
    ++stats_.frames_received;
    if (latest_) {++stats_.frames_dropped;}  // latest frame only: never a queue
    latest_ = std::move(image);
  }
  wake_.notify_one();
}

void DetectorNode::work()
{
  auto next_start = std::chrono::steady_clock::now();
  std::unique_lock<std::mutex> lock(mutex_);
  while (true) {
    // Pace first, then take whatever is newest, so a slow frame never leaves an old one behind.
    wake_.wait_until(lock, next_start, [this] {return stop_;});
    wake_.wait(lock, [this] {return stop_ || latest_ != nullptr;});
    if (stop_) {return;}
    sensor_msgs::msg::Image::UniquePtr image = std::move(latest_);
    next_start = std::chrono::steady_clock::now() + period_;
    lock.unlock();
    process(*image);
    lock.lock();
  }
}

void DetectorNode::process(const sensor_msgs::msg::Image & image)
{
  if (image.header.stamp.sec == 0 && image.header.stamp.nanosec == 0) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++stats_.frames_rejected;
    }
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 5000, "Image with a zero stamp ignored: detections need the image's own time");
    return;
  }
  try {
    const cv::Mat bgr = cv_bridge::toCvCopy(image, sensor_msgs::image_encodings::BGR8)->image;
    const auto start = std::chrono::steady_clock::now();
    const auto found = detector_->detect(bgr);
    const double ms =
      std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now() - start).count();

    vision_msgs::msg::Detection2DArray out;
    out.header = image.header;
    for (const Detection & d : found) {
      vision_msgs::msg::Detection2D item;
      item.header = image.header;
      vision_msgs::msg::ObjectHypothesisWithPose hypothesis;
      hypothesis.hypothesis.class_id =
        d.class_id >= 0 && static_cast<size_t>(d.class_id) < class_names_.size() ?
        class_names_[static_cast<size_t>(d.class_id)] : "class_" + std::to_string(d.class_id);
      hypothesis.hypothesis.score = d.score;
      item.results.push_back(hypothesis);
      item.bbox.center.position.x = 0.5 * (d.box.x1 + d.box.x2);
      item.bbox.center.position.y = 0.5 * (d.box.y1 + d.box.y2);
      item.bbox.size_x = d.box.width();
      item.bbox.size_y = d.box.height();
      out.detections.push_back(std::move(item));
    }
    publisher_->publish(out);
    DetectorStats snapshot;
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++stats_.frames_processed;
      stats_.last_inference_ms = ms;
      stats_.mean_inference_ms +=
        (ms - stats_.mean_inference_ms) / static_cast<double>(stats_.frames_processed);
      snapshot = stats_;
    }
    // A line every 10 s of work, so a run's log says what the detector cost (C5 reads it).
    const auto now = std::chrono::steady_clock::now();
    if (now - last_report_ >= std::chrono::seconds(10)) {
      last_report_ = now;
      RCLCPP_INFO(
        get_logger(),
        "Detector: %lu frames in, %lu processed, %lu dropped for newer ones, %lu failed; "
        "detect() %.1f ms mean, %.1f ms last",
        static_cast<unsigned long>(snapshot.frames_received),
        static_cast<unsigned long>(snapshot.frames_processed),
        static_cast<unsigned long>(snapshot.frames_dropped),
        static_cast<unsigned long>(snapshot.failures), snapshot.mean_inference_ms,
        snapshot.last_inference_ms);
    }
  } catch (const std::exception & e) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      ++stats_.failures;
    }
    RCLCPP_ERROR_THROTTLE(get_logger(), *get_clock(), 5000, "Detection failed: %s", e.what());
  }
}

}  // namespace uamc::detection

RCLCPP_COMPONENTS_REGISTER_NODE(uamc::detection::DetectorNode)
