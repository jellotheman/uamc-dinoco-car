#include "yolox_detector.hpp"

#include <stdexcept>
#include <utility>

namespace uamc::detection
{

YoloxDetector::YoloxDetector(std::unique_ptr<InferenceBackend> backend, const YoloxOptions & options)
: backend_(std::move(backend)), options_(options)
{
  if (!backend_) {throw std::invalid_argument("a detector needs a backend");}
}

std::vector<Detection> YoloxDetector::detect(const cv::Mat & image)
{
  if (image.empty()) {throw std::invalid_argument("empty image");}
  const Letterbox letterbox = compute_letterbox({image.cols, image.rows}, options_.input);
  const cv::Mat input = apply_letterbox(image, letterbox);
  DecodeConfig decode;
  decode.input = options_.input;
  decode.strides = options_.strides;
  decode.num_classes = options_.num_classes;
  decode.score_threshold = options_.score_threshold;
  const RawTensor tensor = backend_->infer(input);
  auto candidates = decode_yolox(tensor, decode);
  return to_source(
    non_max_suppression(std::move(candidates), options_.nms_threshold, options_.max_detections),
    letterbox);
}

}  // namespace uamc::detection
