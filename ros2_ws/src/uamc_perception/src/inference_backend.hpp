// The model seam (T8a): anything that turns a letterboxed 8-bit image into a YOLOX-layout output
// tensor. NCNN is one implementation (ncnn_backend.hpp, built only when NCNN is found); tests and
// T8c's offline evaluation can use others.
#pragma once

#include "opencv2/core.hpp"

#include "detection_core.hpp"

namespace uamc::detection
{

class InferenceBackend
{
public:
  virtual ~InferenceBackend() = default;

  /// `input` is CV_8UC3, already at the network's input size, in the channel order the model's
  /// configuration names. The returned tensor must stay valid until the next call.
  virtual RawTensor infer(const cv::Mat & input) = 0;
};

}  // namespace uamc::detection
