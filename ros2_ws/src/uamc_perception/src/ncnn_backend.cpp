#include "ncnn_backend.hpp"

#include <fstream>
#include <stdexcept>

namespace uamc::detection
{
namespace
{
// YOLOX and YOLOv5 start with a "Focus" slice: every second pixel in four phases stacked as
// channels. The common conversion paths (onnx2ncnn, and a one-line edit of pnnx's output) name it
// YoloV5Focus, which NCNN does not ship as a layer; it is registered here. Phase order: (row 0,
// col 0), (row 1, col 0), (row 0, col 1), (row 1, col 1), as in the YOLO reference code. The layer
// behaves like the YoloV5Focus layer of NCNN's YOLOX example (NCNN is BSD 3-Clause, Copyright
// (C) Tencent); it is written here from that behaviour and the phase order above, not copied.
class YoloV5Focus : public ncnn::Layer
{
public:
  YoloV5Focus() {one_blob_only = true;}

  int forward(const ncnn::Mat & bottom, ncnn::Mat & top, const ncnn::Option & opt) const override
  {
    const int w = bottom.w;
    const int h = bottom.h;
    const int channels = bottom.c;
    const int out_w = w / 2;
    const int out_h = h / 2;
    const int out_channels = channels * 4;
    top.create(out_w, out_h, out_channels, 4u, 1, opt.blob_allocator);
    if (top.empty()) {return -100;}
    for (int p = 0; p < out_channels; ++p) {
      const int phase = p / channels;
      const float * in = bottom.channel(p % channels).row(phase % 2) + phase / 2;
      float * out = top.channel(p);
      for (int i = 0; i < out_h; ++i) {
        for (int j = 0; j < out_w; ++j) {
          *out++ = *in;
          in += 2;
        }
        in += w;  // skip the odd row
      }
    }
    return 0;
  }
};

ncnn::Layer * focus_creator(void *) {return new YoloV5Focus;}
}  // namespace

NcnnBackend::NcnnBackend(const NcnnConfig & config)
: config_(config)
{
  net_.opt.num_threads = config.num_threads;
  net_.opt.use_vulkan_compute = false;
  net_.register_custom_layer("YoloV5Focus", focus_creator);
}

std::unique_ptr<NcnnBackend> NcnnBackend::load(const NcnnConfig & config, std::string & error)
{
  for (const std::string & path : {config.param_path, config.bin_path}) {
    if (path.empty() || !std::ifstream(path).good()) {
      error = "model file not readable: '" + path + "'";
      return nullptr;
    }
  }
  if (config.num_threads < 1) {
    error = "num_threads must be at least 1";
    return nullptr;
  }
  std::unique_ptr<NcnnBackend> backend(new NcnnBackend(config));
  if (backend->net_.load_param(config.param_path.c_str()) != 0) {
    error = "NCNN could not read the param file '" + config.param_path + "'";
    return nullptr;
  }
  if (backend->net_.load_model(config.bin_path.c_str()) != 0) {
    error = "NCNN could not read the bin file '" + config.bin_path + "'";
    return nullptr;
  }
  return backend;
}

RawTensor NcnnBackend::infer(const cv::Mat & input)
{
  if (input.type() != CV_8UC3 || !input.isContinuous()) {
    throw std::invalid_argument("NCNN backend needs a continuous 8-bit 3-channel image");
  }
  ncnn::Mat in = ncnn::Mat::from_pixels(
    input.data, config_.rgb_input ? ncnn::Mat::PIXEL_BGR2RGB : ncnn::Mat::PIXEL_BGR, input.cols,
    input.rows);
  in.substract_mean_normalize(config_.mean.data(), config_.norm.data());
  ncnn::Extractor extractor = net_.create_extractor();
  if (extractor.input(config_.input_name.c_str(), in) != 0) {
    throw std::runtime_error("model has no input blob '" + config_.input_name + "'");
  }
  if (extractor.extract(config_.output_name.c_str(), output_) != 0) {
    throw std::runtime_error("model has no output blob '" + config_.output_name + "'");
  }
  // One row per grid cell, one column per value. A leading batch of one is already dropped by
  // NCNN; a single channel is the same data.
  if (output_.dims == 2 || (output_.dims == 3 && output_.c == 1)) {
    return {static_cast<const float *>(output_.data), output_.h, output_.w};
  }
  throw std::runtime_error(
          "unexpected model output rank " + std::to_string(output_.dims) + " (want rows x columns)");
}

}  // namespace uamc::detection
