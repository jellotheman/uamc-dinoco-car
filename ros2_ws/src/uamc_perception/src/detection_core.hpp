// Model-independent 2-D detection core (T8a, D5): letterbox preprocessing, YOLOX head decode,
// class-wise non-maximum suppression and the map back to source pixels. No NCNN and no ROS, so it
// is testable anywhere and is the one implementation that the detector node and T8c's offline
// evaluation share.
//
// The decode follows the YOLOX head layout as published in the Apache-2.0 YOLOX project
// (Megvii, github.com/Megvii-BaseDetection/YOLOX, `demo_postprocess`): one row per grid cell,
// strides in order, each row [dx, dy, log w, log h, objectness, class scores...]. It is
// re-implemented here from that description.
#pragma once

#include <istream>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

namespace uamc::detection
{

struct Size
{
  int width = 0;
  int height = 0;
};

/// Axis-aligned box in pixels: x to the right, y down, x2 > x1 and y2 > y1.
struct Box
{
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
  float width() const {return x2 - x1;}
  float height() const {return y2 - y1;}
  float area() const {return (width() > 0 && height() > 0) ? width() * height() : 0.0F;}
};

struct Detection
{
  Box box;
  int class_id = 0;
  float score = 0;
};

/// How a source image sits inside the network input: scaled by one factor, top-left aligned
/// (YOLOX style), the right and bottom padded.
struct Letterbox
{
  double scale = 1.0;
  int source_width = 0, source_height = 0;
  int resized_width = 0, resized_height = 0;
  int input_width = 0, input_height = 0;
};

/// The grey the network is trained to see in the padding.
constexpr unsigned char kPadValue = 114;

/// Throws std::invalid_argument for an empty size.
Letterbox compute_letterbox(Size source, Size input);

/// Resize (area for shrinking, linear for growing) and pad. The result is `input` sized and has
/// the source's type; channel order is untouched.
cv::Mat apply_letterbox(const cv::Mat & image, const Letterbox & letterbox);

/// A network output as rows (grid cells) by columns (5 + classes), row-major, not owned.
struct RawTensor
{
  const float * data = nullptr;
  int rows = 0;
  int cols = 0;
};

struct DecodeConfig
{
  Size input{416, 320};  ///< the network input; width and height multiples of the largest stride
  std::vector<int> strides{8, 16, 32};
  int num_classes = 0;
  float score_threshold = 0.3F;  ///< on objectness x class score
};

/// Boxes in network-input pixels whose score (objectness times the best class score) reaches the
/// threshold. Throws std::invalid_argument if the tensor does not have the shape that `config`
/// implies, which is how a model exported for another input size or class count is caught.
std::vector<Detection> decode_yolox(const RawTensor & tensor, const DecodeConfig & config);

/// Class-wise NMS: a box is dropped when a better box of the same class overlaps it with IoU above
/// `iou_threshold`. Best first; at most `max_detections` are kept.
std::vector<Detection> non_max_suppression(
  std::vector<Detection> detections, float iou_threshold, size_t max_detections = 100);

/// Network-input pixels back to source pixels, clipped to the image; boxes with no area left
/// (those that were only padding) are dropped.
std::vector<Detection> to_source(const std::vector<Detection> & detections, const Letterbox & letterbox);

/// A class list: one name per line, `#` comments and blank lines ignored, surrounding whitespace
/// trimmed. Throws std::invalid_argument on a repeated name.
std::vector<std::string> parse_class_names(std::istream & in);

}  // namespace uamc::detection
