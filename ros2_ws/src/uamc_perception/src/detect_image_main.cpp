// detect_image: run the detector core and the NCNN backend over image files, no ROS. The same
// library the node uses, so T8c's offline evaluation and this smoke tool agree with the node.
//
//   detect_image --param m.param --bin m.bin --classes classes.txt [--input 416x320]
//       [--in-name in0] [--out-name out0] [--threads 2] [--rgb] [--mean r,g,b] [--norm r,g,b]
//       [--score 0.4] [--nms 0.45] [--repeat N] image...
//
// Prints one JSON object per image: its detections in source pixels and the mean per-image time of
// the detect() call (preprocess, inference and decode), over `repeat` runs after one warm-up.
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <fstream>
#include <iostream>
#include <string>
#include <vector>

#include "opencv2/imgcodecs.hpp"

#include "ncnn_backend.hpp"
#include "yolox_detector.hpp"

namespace
{
std::vector<float> triple(const std::string & text)
{
  std::vector<float> v;
  size_t at = 0;
  while (at <= text.size()) {
    const size_t comma = text.find(',', at);
    v.push_back(std::stof(text.substr(at, comma == std::string::npos ? std::string::npos : comma - at)));
    if (comma == std::string::npos) {break;}
    at = comma + 1;
  }
  if (v.size() != 3) {throw std::invalid_argument("expected three comma-separated values");}
  return v;
}
}  // namespace

int main(int argc, char ** argv)
{
  using namespace uamc::detection;
  NcnnConfig ncnn;
  YoloxOptions options;
  options.score_threshold = 0.4F;
  std::string classes_path;
  int repeat = 1;
  std::vector<std::string> images;
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      const auto value = [&]() -> std::string {
          if (i + 1 >= argc) {throw std::invalid_argument(arg + " needs a value");}
          return argv[++i];
        };
      if (arg == "--param") {ncnn.param_path = value();}
      else if (arg == "--bin") {ncnn.bin_path = value();}
      else if (arg == "--classes") {classes_path = value();}
      else if (arg == "--in-name") {ncnn.input_name = value();}
      else if (arg == "--out-name") {ncnn.output_name = value();}
      else if (arg == "--threads") {ncnn.num_threads = std::stoi(value());}
      else if (arg == "--rgb") {ncnn.rgb_input = true;}
      else if (arg == "--mean") {const auto v = triple(value()); std::copy(v.begin(), v.end(), ncnn.mean.begin());}
      else if (arg == "--norm") {const auto v = triple(value()); std::copy(v.begin(), v.end(), ncnn.norm.begin());}
      else if (arg == "--score") {options.score_threshold = std::stof(value());}
      else if (arg == "--nms") {options.nms_threshold = std::stof(value());}
      else if (arg == "--repeat") {repeat = std::max(1, std::stoi(value()));}
      else if (arg == "--input") {
        const std::string v = value();
        const auto x = v.find('x');
        if (x == std::string::npos) {throw std::invalid_argument("--input wants WIDTHxHEIGHT");}
        options.input = {std::stoi(v.substr(0, x)), std::stoi(v.substr(x + 1))};
      } else if (!arg.empty() && arg[0] == '-') {throw std::invalid_argument("unknown option " + arg);}
      else {images.push_back(arg);}
    }
    if (images.empty() || classes_path.empty()) {
      throw std::invalid_argument("need --classes and at least one image (see the file header)");
    }
    std::ifstream classes_file(classes_path);
    if (!classes_file) {throw std::invalid_argument("cannot read " + classes_path);}
    const auto names = parse_class_names(classes_file);
    options.num_classes = static_cast<int>(names.size());
    std::string error;
    auto backend = NcnnBackend::load(ncnn, error);
    if (!backend) {throw std::runtime_error(error);}
    YoloxDetector detector(std::move(backend), options);
    for (const std::string & path : images) {
      const cv::Mat image = cv::imread(path, cv::IMREAD_COLOR);  // BGR
      if (image.empty()) {throw std::runtime_error("cannot read image " + path);}
      auto found = detector.detect(image);  // warm-up
      const auto start = std::chrono::steady_clock::now();
      for (int r = 0; r < repeat; ++r) {found = detector.detect(image);}
      const double ms = std::chrono::duration<double, std::milli>(
        std::chrono::steady_clock::now() - start).count() / repeat;
      std::printf("{\"image\":\"%s\",\"width\":%d,\"height\":%d,\"mean_ms\":%.2f,\"detections\":[",
        path.c_str(), image.cols, image.rows, ms);
      for (size_t i = 0; i < found.size(); ++i) {
        const Detection & d = found[i];
        std::printf("%s{\"class\":\"%s\",\"score\":%.3f,\"box\":[%.1f,%.1f,%.1f,%.1f]}", i ? "," : "",
          names[static_cast<size_t>(d.class_id)].c_str(), d.score, d.box.x1, d.box.y1, d.box.x2, d.box.y2);
      }
      std::printf("]}\n");
    }
  } catch (const std::exception & e) {
    std::cerr << "detect_image: " << e.what() << "\n";
    return 2;
  }
  return 0;
}
