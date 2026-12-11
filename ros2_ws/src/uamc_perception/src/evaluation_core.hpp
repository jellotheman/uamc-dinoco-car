// Offline evaluation of a detector against a generated dataset (T8c, D5): per object, was it
// found, what did the T8b observation step make of it (range by known size, light state by
// brightness and hue), and which detections were false. Pure C++ over the shared cores: the
// detections come from `YoloxDetector` (or from the truth boxes, the "oracle"), and the range and
// the light state come from `ObservationPipeline`, so there is one decode and one range and
// light-state implementation. No ROS, no NCNN; `evaluate_detector` is the command line around it.
#pragma once

#include <istream>
#include <map>
#include <optional>
#include <ostream>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "observation_pipeline.hpp"

namespace uamc::evaluation
{

struct PixelRect
{
  double x1 = 0, y1 = 0, x2 = 0, y2 = 0;
};

/// One labelled object of a generated frame (a row of the dataset's objects.tsv).
struct TruthObject
{
  std::string class_name;
  std::string object_id;
  PixelRect box;
  double range_m = 0.0;       ///< from base_link, in the ground plane
  double bearing_rad = 0.0;
  std::string lamp_state;     ///< red, yellow, green; empty when not a signal head
};

struct FrameTruth
{
  std::string frame;
  std::string split;
  std::string session;
  double view_distance_m = -1.0;   ///< what the frame was set up for; negative when unknown
  std::vector<TruthObject> objects;
};

/// Reads objects.tsv (the header is checked against the columns the dataset writer documents) and
/// groups its rows by frame, in file order; a `-` row is a frame with no object. Throws
/// std::invalid_argument on a malformed file.
std::vector<FrameTruth> parse_objects_tsv(std::istream & in);

struct Detected
{
  std::string class_name;   ///< after aliasing: the dataset's own class names
  double score = 0.0;
  PixelRect box;
};

struct Options
{
  double iou_threshold = 0.5;
  std::vector<double> bands{0.5, 1.0, 1.5, 2.0};   ///< distance band centres (m)
  double band_half_width = 0.25;
  observation::PipelineConfig pipeline;            ///< vote rules are overridden to 1 of 1 per frame
};

/// The band (centre, in metres) a range belongs to, or a negative number when it lies outside
/// every band.
double band_of(double range_m, const Options & options);

double iou(const PixelRect & a, const PixelRect & b);

struct ObjectResult
{
  std::string frame, session, split, class_name;
  double band_m = -1.0;
  double true_range_m = 0.0;
  bool found = false;
  double iou = 0.0;
  double score = 0.0;
  std::string confused_with;     ///< a different class that overlapped it when it was not found
  bool range_valid = false;
  double range_error_m = 0.0;    ///< estimated minus true
  std::string lamp_true;         ///< signal heads only
  std::string lamp_read;         ///< "red", "yellow", "green" or "unknown" (found heads only)
};

struct FalsePositive
{
  std::string frame, session, split, class_name;
  double score = 0.0;
  double view_distance_m = -1.0;
  double band_m = -1.0;          ///< the band of the frame's set-up distance
};

struct FrameResult
{
  std::vector<ObjectResult> objects;
  std::vector<FalsePositive> false_positives;
};

/// One frame. A truth object is found when a detection of its class overlaps it by at least the
/// IoU threshold (each detection serves one object); the found box is then run through a fresh
/// `ObservationPipeline` (one frame, no voting) for its range and, for a signal head, its lamp
/// state. Detections that serve no object are false positives. `camera` may be empty (no ranges).
FrameResult evaluate_frame(
  const FrameTruth & truth, const std::vector<Detected> & detections, const cv::Mat & image,
  const std::optional<observation::CameraGeometry> & camera, const Options & options);

/// The results file: a header and one row per object and per false positive.
extern const std::vector<std::string> kResultColumns;
void write_results_header(std::ostream & out);
void write_results(std::ostream & out, const FrameResult & result);

/// The oracle's detections: the truth boxes, score 1.
std::vector<Detected> oracle_detections(const FrameTruth & truth);

}  // namespace uamc::evaluation
