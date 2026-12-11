// One image in, source-pixel detections out, with the model behind an InferenceBackend.
#pragma once

#include <memory>
#include <vector>

#include "opencv2/core.hpp"

#include "detection_core.hpp"
#include "inference_backend.hpp"

namespace uamc::detection
{

struct YoloxOptions
{
  Size input{416, 320};
  std::vector<int> strides{8, 16, 32};
  int num_classes = 0;
  float score_threshold = 0.3F;
  float nms_threshold = 0.45F;
  size_t max_detections = 50;
};

class YoloxDetector
{
public:
  YoloxDetector(std::unique_ptr<InferenceBackend> backend, const YoloxOptions & options);

  /// `image` is CV_8UC3 in the channel order the backend expects. Boxes are in the image's own
  /// pixels. Throws std::invalid_argument for an empty image or a tensor of the wrong shape.
  std::vector<Detection> detect(const cv::Mat & image);

  const YoloxOptions & options() const {return options_;}

private:
  std::unique_ptr<InferenceBackend> backend_;
  YoloxOptions options_;
};

}  // namespace uamc::detection
