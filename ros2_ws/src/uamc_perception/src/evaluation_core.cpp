#include "evaluation_core.hpp"

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <limits>
#include <sstream>
#include <stdexcept>

namespace uamc::evaluation
{
namespace
{

// The columns of the dataset's objects.tsv: uamc_sim/dataset_writer.py OBJECT_COLUMNS.
const std::vector<std::string> kObjectColumns{
  "frame", "split", "session", "class", "object_id", "x1", "y1", "x2", "y2", "range_m", "bearing_rad",
  "lamp_state", "view_distance_m"};

std::vector<std::string> split_tabs(const std::string & line)
{
  std::vector<std::string> fields;
  size_t at = 0;
  while (true) {
    const size_t tab = line.find('\t', at);
    fields.push_back(line.substr(at, tab == std::string::npos ? std::string::npos : tab - at));
    if (tab == std::string::npos) {break;}
    at = tab + 1;
  }
  return fields;
}

double number(const std::string & text, double fallback)
{
  return text.empty() ? fallback : std::stod(text);
}

observation::PixelBox to_pixel_box(const PixelRect & r)
{
  return {(r.x1 + r.x2) / 2.0, (r.y1 + r.y2) / 2.0, r.x2 - r.x1, r.y2 - r.y1};
}

}  // namespace

std::vector<FrameTruth> parse_objects_tsv(std::istream & in)
{
  std::string line;
  if (!std::getline(in, line)) {throw std::invalid_argument("objects.tsv is empty");}
  if (split_tabs(line) != kObjectColumns) {
    throw std::invalid_argument("objects.tsv does not have the columns the dataset writer documents");
  }
  std::vector<FrameTruth> frames;
  std::map<std::string, size_t> at;
  while (std::getline(in, line)) {
    if (line.empty()) {continue;}
    const auto f = split_tabs(line);
    if (f.size() != kObjectColumns.size()) {
      throw std::invalid_argument("objects.tsv row with " + std::to_string(f.size()) + " columns: " + line);
    }
    auto found = at.find(f[0]);
    if (found == at.end()) {
      FrameTruth frame;
      frame.frame = f[0];
      frame.split = f[1];
      frame.session = f[2];
      frame.view_distance_m = number(f[12], -1.0);
      frames.push_back(frame);
      found = at.emplace(f[0], frames.size() - 1).first;
    }
    if (f[3] == "-") {continue;}
    TruthObject object;
    object.class_name = f[3];
    object.object_id = f[4];
    object.box = {std::stod(f[5]), std::stod(f[6]), std::stod(f[7]), std::stod(f[8])};
    object.range_m = std::stod(f[9]);
    object.bearing_rad = std::stod(f[10]);
    object.lamp_state = f[11];
    frames[found->second].objects.push_back(object);
  }
  return frames;
}

double band_of(double range_m, const Options & options)
{
  for (const double centre : options.bands) {
    if (std::abs(range_m - centre) <= options.band_half_width + 1e-9) {return centre;}
  }
  return -1.0;
}

double iou(const PixelRect & a, const PixelRect & b)
{
  const double w = std::min(a.x2, b.x2) - std::max(a.x1, b.x1);
  const double h = std::min(a.y2, b.y2) - std::max(a.y1, b.y1);
  if (w <= 0 || h <= 0) {return 0.0;}
  const double inter = w * h;
  const double uni = (a.x2 - a.x1) * (a.y2 - a.y1) + (b.x2 - b.x1) * (b.y2 - b.y1) - inter;
  return uni > 0 ? inter / uni : 0.0;
}

std::vector<Detected> oracle_detections(const FrameTruth & truth)
{
  std::vector<Detected> out;
  for (const auto & object : truth.objects) {out.push_back({object.class_name, 1.0, object.box});}
  return out;
}

FrameResult evaluate_frame(
  const FrameTruth & truth, const std::vector<Detected> & detections, const cv::Mat & image,
  const std::optional<observation::CameraGeometry> & camera, const Options & options)
{
  FrameResult result;
  std::vector<bool> used(detections.size(), false);
  for (const auto & object : truth.objects) {
    ObjectResult r;
    r.frame = truth.frame;
    r.session = truth.session;
    r.split = truth.split;
    r.class_name = object.class_name;
    r.true_range_m = object.range_m;
    r.band_m = band_of(object.range_m, options);
    r.lamp_true = object.lamp_state;
    int best = -1;
    double best_iou = 0.0;
    double other_iou = 0.0;
    for (size_t i = 0; i < detections.size(); ++i) {
      const double v = iou(object.box, detections[i].box);
      if (detections[i].class_name == object.class_name) {
        if (!used[i] && v > best_iou) {best = static_cast<int>(i); best_iou = v;}
      } else if (v > other_iou && v >= options.iou_threshold) {
        other_iou = v;
        r.confused_with = detections[i].class_name;
      }
    }
    if (best >= 0 && best_iou >= options.iou_threshold) {
      used[static_cast<size_t>(best)] = true;
      const Detected & d = detections[static_cast<size_t>(best)];
      r.found = true;
      r.iou = best_iou;
      r.score = d.score;
      r.confused_with.clear();
      // The observation step over this one detection: no voting, a fresh pipeline per object.
      observation::PipelineConfig config = options.pipeline;
      config.sign_rule = {1, 1};
      config.signal_rule = {1, 1};
      observation::ObservationPipeline pipeline(config);
      observation::FrameInput input;
      input.image = image;
      input.camera = camera;
      input.detections.push_back({d.class_name, d.score, to_pixel_box(d.box)});
      const auto seen = pipeline.process(input);
      if (object.class_name == config.light_class) {
        if (!seen.signals.empty()) {
          const auto & s = seen.signals.front();
          r.lamp_read = observation::to_string(s.state);
          if (s.placement.valid) {
            r.range_valid = true;
            r.range_error_m = s.placement.range_m - object.range_m;
          }
        }
      } else if (!seen.signs.empty()) {
        const auto & s = seen.signs.front();
        if (s.placement.valid) {
          r.range_valid = true;
          r.range_error_m = s.placement.range_m - object.range_m;
        }
      }
    }
    result.objects.push_back(r);
  }
  for (size_t i = 0; i < detections.size(); ++i) {
    if (used[i]) {continue;}
    FalsePositive fp;
    fp.frame = truth.frame;
    fp.session = truth.session;
    fp.split = truth.split;
    fp.class_name = detections[i].class_name;
    fp.score = detections[i].score;
    fp.view_distance_m = truth.view_distance_m;
    fp.band_m = truth.view_distance_m >= 0 ? band_of(truth.view_distance_m, options) : -1.0;
    result.false_positives.push_back(fp);
  }
  return result;
}

const std::vector<std::string> kResultColumns{
  "kind", "frame", "split", "session", "class", "band_m", "true_range_m", "found", "iou", "score",
  "confused_with", "range_valid", "range_error_m", "lamp_true", "lamp_read", "view_distance_m"};

void write_results_header(std::ostream & out)
{
  for (size_t i = 0; i < kResultColumns.size(); ++i) {out << (i ? "\t" : "") << kResultColumns[i];}
  out << '\n';
}

void write_results(std::ostream & out, const FrameResult & result)
{
  out << std::fixed << std::setprecision(4);
  for (const auto & r : result.objects) {
    out << "object\t" << r.frame << '\t' << r.split << '\t' << r.session << '\t' << r.class_name << '\t'
        << r.band_m << '\t' << r.true_range_m << '\t' << (r.found ? 1 : 0) << '\t' << r.iou << '\t' << r.score
        << '\t' << r.confused_with << '\t' << (r.range_valid ? 1 : 0) << '\t'
        << (r.range_valid ? std::to_string(r.range_error_m) : std::string()) << '\t' << r.lamp_true << '\t'
        << r.lamp_read << "\t\n";
  }
  for (const auto & f : result.false_positives) {
    out << "false_positive\t" << f.frame << '\t' << f.split << '\t' << f.session << '\t' << f.class_name << '\t'
        << f.band_m << "\t\t0\t\t" << f.score << "\t\t\t\t\t\t" << f.view_distance_m << '\n';
  }
}

}  // namespace uamc::evaluation
