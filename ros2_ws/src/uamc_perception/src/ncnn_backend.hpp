// The NCNN implementation of the model seam (T8a). Compiled only when CMake finds NCNN
// (`find_package(ncnn)`, optionally `-Dncnn_DIR=<prefix>/lib/cmake/ncnn`); see the package README
// for getting NCNN on WSL and the Pi.
#pragma once

#include <array>
#include <memory>
#include <string>

#include "net.h"  // NCNN (installed as <prefix>/include/ncnn/net.h)

#include "inference_backend.hpp"

namespace uamc::detection
{

struct NcnnConfig
{
  std::string param_path;
  std::string bin_path;
  std::string input_name = "in0";
  std::string output_name = "out0";
  int num_threads = 2;
  /// The model wants RGB; the image given to infer() is BGR (OpenCV's order).
  bool rgb_input = false;
  /// Applied as (pixel - mean) * norm per channel in the model's channel order. The default is
  /// the identity, the official YOLOX export's expectation (0-255, no normalisation).
  std::array<float, 3> mean{0.F, 0.F, 0.F};
  std::array<float, 3> norm{1.F, 1.F, 1.F};
};

class NcnnBackend : public InferenceBackend
{
public:
  /// Loads the model. Returns null and fills `error` if a file is missing or NCNN rejects it.
  static std::unique_ptr<NcnnBackend> load(const NcnnConfig & config, std::string & error);

  RawTensor infer(const cv::Mat & input) override;

private:
  explicit NcnnBackend(const NcnnConfig & config);
  NcnnConfig config_;
  ncnn::Net net_;
  ncnn::Mat output_;
};

}  // namespace uamc::detection
