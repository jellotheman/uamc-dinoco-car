#include "observation_pipeline.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

namespace uamc::observation
{
namespace
{

cv::Rect crop_rect(const PixelBox & box, const cv::Size & image)
{
  const int x0 = std::max(0, static_cast<int>(std::floor(box.cx - box.width / 2.0)));
  const int y0 = std::max(0, static_cast<int>(std::floor(box.cy - box.height / 2.0)));
  const int x1 = std::min(image.width, static_cast<int>(std::ceil(box.cx + box.width / 2.0)));
  const int y1 = std::min(image.height, static_cast<int>(std::ceil(box.cy + box.height / 2.0)));
  return cv::Rect(x0, y0, std::max(0, x1 - x0), std::max(0, y1 - y0));
}

}  // namespace

PipelineConfig pipeline_config_from(ParameterSource & source, PipelineConfig config)
{
  config.light_class = source.text("light_class", config.light_class);
  config.pedestrian_class = source.text("pedestrian_class", config.pedestrian_class);
  config.car_class = source.text("car_class", config.car_class);
  config.sign_height_m = source.number("sign_height_m", config.sign_height_m);
  config.light_height_m = source.number("light_height_m", config.light_height_m);
  const auto rule = [&source](const char * name, VoteRule fallback) {
      VoteRule r;
      r.window = static_cast<int>(source.integer(std::string(name) + "_window", fallback.window));
      r.required = static_cast<int>(source.integer(std::string(name) + "_required", fallback.required));
      return r;
    };
  config.sign_rule = rule("sign", config.sign_rule);
  config.signal_rule = rule("signal", config.signal_rule);
  config.object_rule = rule("object", config.object_rule);
  config.known_size.pixel_sigma = source.number("pixel_sigma_px", config.known_size.pixel_sigma);
  config.known_size.min_height_px = source.number("min_box_height_px", config.known_size.min_height_px);
  config.light.min_peak = static_cast<int>(source.integer("light_min_peak", config.light.min_peak));
  config.light.min_contrast = static_cast<int>(source.integer("light_min_contrast", config.light.min_contrast));
  config.lidar.margin_rad = source.number("lidar_margin_rad", config.lidar.margin_rad);
  config.lidar.min_points = static_cast<size_t>(
    source.integer("lidar_min_points", static_cast<int64_t>(config.lidar.min_points)));
  config.lidar.cluster_gap_m = source.number("lidar_cluster_gap_m", config.lidar.cluster_gap_m);
  return config;
}

std::string MapParameters::text(const std::string & name, const std::string & fallback)
{
  const auto found = values_.find(name);
  return found == values_.end() ? fallback : found->second;
}

double MapParameters::number(const std::string & name, double fallback)
{
  const auto found = values_.find(name);
  return found == values_.end() ? fallback : std::stod(found->second);
}

int64_t MapParameters::integer(const std::string & name, int64_t fallback)
{
  const auto found = values_.find(name);
  return found == values_.end() ? fallback : static_cast<int64_t>(std::stoll(found->second));
}

ObservationPipeline::ObservationPipeline(PipelineConfig config)
: config_(std::move(config)), signs_(config_.sign_rule), lights_(config_.signal_rule),
  objects_(config_.object_rule)
{
}

void ObservationPipeline::reset()
{
  signs_.reset();
  lights_.reset();
  objects_.reset();
}

FrameResult ObservationPipeline::process(const FrameInput & frame)
{
  FrameResult result;
  std::vector<Hit> sign_hits;
  std::vector<Hit> object_hits;
  std::vector<Hit> light_hits;
  std::optional<size_t> housing;  // the strongest housing in this frame
  LightReading reading;
  KnownSizeOptions known_size = config_.known_size;
  known_size.image_height_px = frame.image.empty() ? 0 : frame.image.rows;

  for (size_t i = 0; i < frame.detections.size(); ++i) {
    const auto & d = frame.detections[i];
    if (d.class_name == config_.light_class) {
      if (!housing || d.score > frame.detections[*housing].score) {
        housing = i;
      }
    } else if (d.class_name == config_.pedestrian_class || d.class_name == config_.car_class) {
      object_hits.push_back({d.class_name, d.score, i});
    } else {
      sign_hits.push_back({d.class_name, d.score, i});
    }
  }

  if (housing) {
    const auto & d = frame.detections[*housing];
    if (frame.image.empty()) {
      reading.reason = "no image for the housing crop";
    } else if (cut_by_vertical_edge(d.box, frame.image.rows, known_size.edge_margin_px)) {
      // The thirds of a truncated housing no longer line up with the lamps.
      reading.reason = "housing cut by the image edge, lamps not read";
    } else {
      const cv::Rect rect = crop_rect(d.box, frame.image.size());
      reading = read_light_state(frame.image(rect), config_.light);
    }
    if (reading.state != LightColour::Unknown) {
      light_hits.push_back({to_string(reading.state), reading.confidence, *housing});
    }
  }

  for (const auto & vote : signs_.push(sign_hits)) {
    if (!vote.confirmed || !vote.present) {
      continue;
    }
    SignSeen seen;
    seen.sign_class = vote.key;
    seen.confidence = vote.confidence;
    seen.votes = vote.votes;
    seen.window = vote.window;
    if (frame.camera) {
      seen.placement = place_by_known_size(
        *frame.camera, frame.detections[vote.index].box, config_.sign_height_m, known_size);
    } else {
      seen.placement.reason = "no camera calibration or transform for this frame";
    }
    result.signs.push_back(std::move(seen));
  }

  // The window moves on a frame with no housing too, so a state cannot outlive the light.
  const auto light_votes = lights_.push(light_hits);
  if (housing) {
    SignalSeen seen;
    seen.reason = reading.reason;
    const Vote * best = nullptr;
    for (const auto & vote : light_votes) {
      if (vote.confirmed && (best == nullptr || vote.votes > best->votes)) {
        best = &vote;
      }
    }
    if (best != nullptr) {
      seen.state = best->key == "red" ? LightColour::Red :
        best->key == "yellow" ? LightColour::Yellow : LightColour::Green;
      seen.confidence = best->confidence;
      seen.votes = best->votes;
      seen.window = best->window;
      seen.reason = "confirmed by vote";
    } else {
      seen.window = config_.signal_rule.window;
      if (seen.reason.empty()) {
        seen.reason = "no state confirmed yet";
      }
    }
    if (frame.camera) {
      seen.placement = place_by_known_size(
        *frame.camera, frame.detections[*housing].box, config_.light_height_m, known_size);
    } else {
      seen.placement.reason = "no camera calibration or transform for this frame";
    }
    result.signals.push_back(std::move(seen));
  }

  std::map<size_t, Placement> placements;
  for (const auto & vote : objects_.push(object_hits)) {
    if (!vote.confirmed || !vote.present) {
      continue;
    }
    ObjectSeen seen;
    seen.kind = vote.key == config_.car_class ? ObjectKind::ObstacleCar : ObjectKind::Pedestrian;
    seen.confidence = vote.confidence;
    seen.votes = vote.votes;
    seen.window = vote.window;
    Placement placement;
    if (!frame.camera) {
      placement.reason = "no camera calibration or transform for this frame";
    } else if (!frame.scan) {
      placement.reason = "no scan close enough in time";
    } else {
      placement = place_by_lidar(
        *frame.scan, box_bearing_span(*frame.camera, frame.detections[vote.index].box),
        config_.lidar);
    }
    if (!placement.valid) {
      result.unplaced.push_back(vote.key + ": " + placement.reason);
      continue;
    }
    seen.placement = placement;
    placements.emplace(vote.index, placement);
    result.objects.push_back(std::move(seen));
  }
  for (const auto & hit : object_hits) {
    const auto placed = placements.find(hit.index);
    result.hazards.push_back({
      frame.camera ? box_bearing_span(*frame.camera, frame.detections[hit.index].box) : BearingSpan{},
      placed == placements.end() ? Placement{} : placed->second});
  }
  return result;
}

}  // namespace uamc::observation
