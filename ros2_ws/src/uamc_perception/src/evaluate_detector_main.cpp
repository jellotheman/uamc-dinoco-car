// evaluate_detector: run a detector (or the truth boxes) over a generated dataset split and write
// one results row per labelled object and per false positive (T8c). The detector is the node's own
// `YoloxDetector`; range and light state come from `ObservationPipeline`: see evaluation_core.hpp.
// `uamc_sim`'s accuracy_table turns the results into the markdown table.
//
//   evaluate_detector --dataset DIR --split holdout|val|train|all --mode oracle|model --out results.tsv
//       [--iou 0.5] [--limit N] [--alias model_name=our_name,...]
//       [--obs name=value ...]  the node's observation.yaml values (light thresholds, sizes, classes)
//       [--strides 8,16,32]
//       model mode: --param m.param --bin m.bin --classes classes.txt [--input 416x320]
//       [--in-name in0] [--out-name out0] [--threads 2] [--rgb] [--mean r,g,b] [--norm r,g,b]
//       [--score 0.3] [--nms 0.45]
//
// `--mode oracle` takes the labelled boxes as the detections (perfect detection): it measures the
// range and light-state steps alone. `--mode model` needs a build with NCNN.
#include <algorithm>
#include <cstdio>
#include <fstream>
#include <iostream>
#include <map>
#include <sstream>
#include <string>
#include <vector>

#include "opencv2/core.hpp"
#include "opencv2/imgcodecs.hpp"

#include "evaluation_core.hpp"
#include "yolox_detector.hpp"
#ifdef UAMC_HAVE_NCNN
#include "ncnn_backend.hpp"
#endif

namespace
{
using namespace uamc;

std::vector<float> triple(const std::string & text)
{
  std::vector<float> v;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ',')) {v.push_back(std::stof(part));}
  if (v.size() != 3) {throw std::invalid_argument("expected three comma-separated values");}
  return v;
}

std::map<std::string, std::string> parse_aliases(const std::string & text)
{
  std::map<std::string, std::string> aliases;
  std::stringstream ss(text);
  std::string part;
  while (std::getline(ss, part, ',')) {
    const auto eq = part.find('=');
    if (eq == std::string::npos) {throw std::invalid_argument("--alias wants from=to,from=to");}
    aliases[part.substr(0, eq)] = part.substr(eq + 1);
  }
  return aliases;
}

std::optional<observation::CameraGeometry> read_camera(const std::string & path, cv::Size & size)
{
  cv::FileStorage fs(path, cv::FileStorage::READ);
  if (!fs.isOpened()) {throw std::runtime_error("cannot read " + path);}
  std::vector<double> rotation;
  std::vector<double> origin;
  fs["camera_from_body"] >> rotation;
  fs["camera_origin_in_body"] >> origin;
  if (rotation.size() != 9 || origin.size() != 3) {
    throw std::runtime_error(path + ": camera_from_body needs 9 numbers and camera_origin_in_body 3");
  }
  observation::CameraGeometry camera;
  fs["fx"] >> camera.calibration.fx;
  fs["fy"] >> camera.calibration.fy;
  fs["cx"] >> camera.calibration.cx;
  fs["cy"] >> camera.calibration.cy;
  int w = 0;
  int h = 0;
  fs["width"] >> w;
  fs["height"] >> h;
  size = {w, h};
  const tf2::Matrix3x3 r(
    rotation[0], rotation[1], rotation[2], rotation[3], rotation[4], rotation[5], rotation[6], rotation[7],
    rotation[8]);
  // optical = R * (body - origin)
  camera.camera_from_body = tf2::Transform(r, r * tf2::Vector3(-origin[0], -origin[1], -origin[2]));
  return camera;
}
}  // namespace

int main(int argc, char ** argv)
{
  std::string dataset;
  std::string split = "holdout";
  std::string mode;
  std::string out_path;
  std::string classes_path;
  std::map<std::string, std::string> aliases;
  std::map<std::string, std::string> observation_values;
  size_t limit = 0;
  evaluation::Options options;
  detection::YoloxOptions yolox;
  yolox.score_threshold = 0.3F;
#ifdef UAMC_HAVE_NCNN
  detection::NcnnConfig ncnn;
  std::string param_given;
#endif
  try {
    for (int i = 1; i < argc; ++i) {
      const std::string arg = argv[i];
      const auto value = [&]() -> std::string {
          if (i + 1 >= argc) {throw std::invalid_argument(arg + " needs a value");}
          return argv[++i];
        };
      if (arg == "--dataset") {dataset = value();}
      else if (arg == "--split") {split = value();}
      else if (arg == "--mode") {mode = value();}
      else if (arg == "--out") {out_path = value();}
      else if (arg == "--iou") {options.iou_threshold = std::stod(value());}
      else if (arg == "--limit") {limit = static_cast<size_t>(std::stoul(value()));}
      else if (arg == "--alias") {aliases = parse_aliases(value());}
      else if (arg == "--classes") {classes_path = value();}
      else if (arg == "--obs") {
        const std::string v = value();
        const auto eq = v.find('=');
        if (eq == std::string::npos) {throw std::invalid_argument("--obs wants name=value");}
        observation_values[v.substr(0, eq)] = v.substr(eq + 1);
      }
      else if (arg == "--strides") {
        yolox.strides.clear();
        std::stringstream ss(value());
        std::string part;
        while (std::getline(ss, part, ',')) {yolox.strides.push_back(std::stoi(part));}
      }
      else if (arg == "--score") {yolox.score_threshold = std::stof(value());}
      else if (arg == "--nms") {yolox.nms_threshold = std::stof(value());}
      else if (arg == "--input") {
        const std::string v = value();
        const auto x = v.find('x');
        if (x == std::string::npos) {throw std::invalid_argument("--input wants WIDTHxHEIGHT");}
        yolox.input = {std::stoi(v.substr(0, x)), std::stoi(v.substr(x + 1))};
      }
#ifdef UAMC_HAVE_NCNN
      else if (arg == "--param") {ncnn.param_path = value();}
      else if (arg == "--bin") {ncnn.bin_path = value();}
      else if (arg == "--in-name") {ncnn.input_name = value();}
      else if (arg == "--out-name") {ncnn.output_name = value();}
      else if (arg == "--threads") {ncnn.num_threads = std::stoi(value());}
      else if (arg == "--rgb") {ncnn.rgb_input = true;}
      else if (arg == "--mean") {const auto v = triple(value()); std::copy(v.begin(), v.end(), ncnn.mean.begin());}
      else if (arg == "--norm") {const auto v = triple(value()); std::copy(v.begin(), v.end(), ncnn.norm.begin());}
#endif
      else {throw std::invalid_argument("unknown option " + arg + " (see the file header)");}
    }
    observation::MapParameters parameters(observation_values);
    options.pipeline = observation::pipeline_config_from(parameters, options.pipeline);
    if (dataset.empty() || out_path.empty() || (mode != "oracle" && mode != "model")) {
      throw std::invalid_argument("need --dataset, --out and --mode oracle|model (see the file header)");
    }

    std::ifstream objects_file(dataset + "/objects.tsv");
    if (!objects_file) {throw std::runtime_error("cannot read " + dataset + "/objects.tsv");}
    auto frames = evaluation::parse_objects_tsv(objects_file);
    if (split != "all") {
      frames.erase(std::remove_if(frames.begin(), frames.end(),
        [&](const evaluation::FrameTruth & f) {return f.split != split;}), frames.end());
    }
    if (limit > 0 && frames.size() > limit) {frames.resize(limit);}
    if (frames.empty()) {throw std::runtime_error("no frames in split '" + split + "'");}
    cv::Size size;
    const auto camera = read_camera(dataset + "/camera.json", size);

    std::unique_ptr<detection::YoloxDetector> detector;
    std::vector<std::string> names;
    if (mode == "model") {
#ifdef UAMC_HAVE_NCNN
      if (classes_path.empty()) {throw std::invalid_argument("model mode needs --classes");}
      std::ifstream classes_file(classes_path);
      if (!classes_file) {throw std::runtime_error("cannot read " + classes_path);}
      names = detection::parse_class_names(classes_file);
      yolox.num_classes = static_cast<int>(names.size());
      std::string error;
      auto backend = detection::NcnnBackend::load(ncnn, error);
      if (!backend) {throw std::runtime_error(error);}
      detector = std::make_unique<detection::YoloxDetector>(std::move(backend), yolox);
#else
      throw std::runtime_error("this build has no NCNN: model mode is unavailable (see the package README)");
#endif
    }

    std::ofstream out(out_path);
    if (!out) {throw std::runtime_error("cannot write " + out_path);}
    evaluation::write_results_header(out);
    size_t done = 0;
    for (const auto & truth : frames) {
      const cv::Mat image = cv::imread(dataset + "/images/" + truth.split + "/" + truth.frame + ".jpg", cv::IMREAD_COLOR);
      if (image.empty()) {throw std::runtime_error("cannot read the image of frame " + truth.frame);}
      std::vector<evaluation::Detected> detections;
      if (mode == "oracle") {
        detections = evaluation::oracle_detections(truth);
      } else {
        for (const auto & d : detector->detect(image)) {
          std::string name = names[static_cast<size_t>(d.class_id)];
          if (const auto a = aliases.find(name); a != aliases.end()) {name = a->second;}
          detections.push_back({name, d.score, {d.box.x1, d.box.y1, d.box.x2, d.box.y2}});
        }
      }
      evaluation::write_results(out, evaluation::evaluate_frame(truth, detections, image, camera, options));
      if (++done % 100 == 0) {std::cerr << done << " of " << frames.size() << " frames\n";}
    }
    std::cerr << "evaluated " << done << " frames (" << mode << ", split " << split << ") -> " << out_path << "\n";
  } catch (const std::exception & e) {
    std::cerr << "evaluate_detector: " << e.what() << "\n";
    return 2;
  }
  return 0;
}
