#include "detection_core.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <unordered_set>

#include "opencv2/imgproc.hpp"

namespace uamc::detection
{

Letterbox compute_letterbox(Size source, Size input)
{
  if (source.width <= 0 || source.height <= 0 || input.width <= 0 || input.height <= 0) {
    throw std::invalid_argument("letterbox sizes must be positive");
  }
  Letterbox box;
  box.source_width = source.width;
  box.source_height = source.height;
  box.input_width = input.width;
  box.input_height = input.height;
  box.scale = std::min(
    static_cast<double>(input.width) / source.width, static_cast<double>(input.height) / source.height);
  box.resized_width = std::clamp(
    static_cast<int>(std::lround(source.width * box.scale)), 1, input.width);
  box.resized_height = std::clamp(
    static_cast<int>(std::lround(source.height * box.scale)), 1, input.height);
  return box;
}

cv::Mat apply_letterbox(const cv::Mat & image, const Letterbox & letterbox)
{
  if (image.empty() || image.cols != letterbox.source_width || image.rows != letterbox.source_height) {
    throw std::invalid_argument("image does not match the letterbox's source size");
  }
  cv::Mat out(
    letterbox.input_height, letterbox.input_width, image.type(), cv::Scalar::all(kPadValue));
  cv::Mat resized;
  const bool shrinking = letterbox.scale < 1.0;
  cv::resize(
    image, resized, cv::Size(letterbox.resized_width, letterbox.resized_height), 0, 0,
    shrinking ? cv::INTER_AREA : cv::INTER_LINEAR);
  resized.copyTo(out(cv::Rect(0, 0, letterbox.resized_width, letterbox.resized_height)));
  return out;
}

std::vector<Detection> decode_yolox(const RawTensor & tensor, const DecodeConfig & config)
{
  if (config.strides.empty() || config.num_classes <= 0) {
    throw std::invalid_argument("decode needs strides and a class count");
  }
  const int largest = *std::max_element(config.strides.begin(), config.strides.end());
  if (config.input.width <= 0 || config.input.height <= 0 ||
    config.input.width % largest != 0 || config.input.height % largest != 0)
  {
    throw std::invalid_argument("input size must be a multiple of the largest stride");
  }
  long expected_rows = 0;
  for (int stride : config.strides) {
    expected_rows += static_cast<long>(config.input.width / stride) * (config.input.height / stride);
  }
  const int expected_cols = 5 + config.num_classes;
  if (tensor.data == nullptr || tensor.rows != expected_rows || tensor.cols != expected_cols) {
    throw std::invalid_argument(
            "model output is " + std::to_string(tensor.rows) + " x " + std::to_string(tensor.cols) +
            ", expected " + std::to_string(expected_rows) + " x " + std::to_string(expected_cols) +
            " (input size, strides and class count must match the model)");
  }

  std::vector<Detection> found;
  long row = 0;
  for (int stride : config.strides) {
    const int grid_w = config.input.width / stride;
    const int grid_h = config.input.height / stride;
    for (int gy = 0; gy < grid_h; ++gy) {
      for (int gx = 0; gx < grid_w; ++gx, ++row) {
        const float * r = tensor.data + row * tensor.cols;
        const float objectness = r[4];
        // The best class score cannot exceed 1, so a low objectness is final.
        if (objectness < config.score_threshold) {continue;}
        int best = 0;
        for (int c = 1; c < config.num_classes; ++c) {
          if (r[5 + c] > r[5 + best]) {best = c;}
        }
        const float score = objectness * r[5 + best];
        if (score < config.score_threshold) {continue;}
        const float cx = (gx + r[0]) * stride;
        const float cy = (gy + r[1]) * stride;
        const float w = std::exp(r[2]) * stride;
        const float h = std::exp(r[3]) * stride;
        found.push_back({{cx - w / 2, cy - h / 2, cx + w / 2, cy + h / 2}, best, score});
      }
    }
  }
  return found;
}

namespace
{
float iou(const Box & a, const Box & b)
{
  const float iw = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
  const float ih = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
  if (iw <= 0 || ih <= 0) {return 0.0F;}
  const float inter = iw * ih;
  const float uni = a.area() + b.area() - inter;
  return uni > 0 ? inter / uni : 0.0F;
}
}  // namespace

std::vector<Detection> non_max_suppression(
  std::vector<Detection> detections, float iou_threshold, size_t max_detections)
{
  std::stable_sort(
    detections.begin(), detections.end(),
    [](const Detection & a, const Detection & b) {return a.score > b.score;});
  std::vector<Detection> kept;
  for (const Detection & candidate : detections) {
    if (kept.size() >= max_detections) {break;}
    const bool suppressed = std::any_of(
      kept.begin(), kept.end(), [&](const Detection & k) {
        return k.class_id == candidate.class_id && iou(k.box, candidate.box) > iou_threshold;
      });
    if (!suppressed) {kept.push_back(candidate);}
  }
  return kept;
}

std::vector<Detection> to_source(const std::vector<Detection> & detections, const Letterbox & letterbox)
{
  std::vector<Detection> out;
  const float inverse = static_cast<float>(1.0 / letterbox.scale);
  const float max_x = static_cast<float>(letterbox.source_width);
  const float max_y = static_cast<float>(letterbox.source_height);
  for (Detection d : detections) {
    d.box.x1 = std::clamp(d.box.x1 * inverse, 0.0F, max_x);
    d.box.x2 = std::clamp(d.box.x2 * inverse, 0.0F, max_x);
    d.box.y1 = std::clamp(d.box.y1 * inverse, 0.0F, max_y);
    d.box.y2 = std::clamp(d.box.y2 * inverse, 0.0F, max_y);
    if (d.box.area() > 0) {out.push_back(d);}
  }
  return out;
}

std::vector<std::string> parse_class_names(std::istream & in)
{
  std::vector<std::string> names;
  std::unordered_set<std::string> seen;
  std::string line;
  while (std::getline(in, line)) {
    const auto first = line.find_first_not_of(" \t\r\n");
    if (first == std::string::npos || line[first] == '#') {continue;}
    const auto last = line.find_last_not_of(" \t\r\n");
    std::string name = line.substr(first, last - first + 1);
    if (!seen.insert(name).second) {
      throw std::invalid_argument("class list repeats '" + name + "'");
    }
    names.push_back(std::move(name));
  }
  return names;
}

}  // namespace uamc::detection
