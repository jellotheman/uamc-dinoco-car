// One processed frame of the observation step (T8b, D5): the detector's boxes, the image they came
// from and the latest scan in, voted and placed signs, light states and objects out. Pure C++
// over the voting, range and light-state cores; the node only moves messages in and out.
#pragma once

#include <optional>
#include <string>
#include <vector>

#include "opencv2/core.hpp"

#include "frame_voter.hpp"
#include "light_state.hpp"
#include "range_estimation.hpp"

namespace uamc::observation
{

/// One detector box, by the class name the model's class list gave it.
struct Detected
{
  std::string class_name;
  double score = 0.0;
  PixelBox box;
};

struct PipelineConfig
{
  // What the detector's class names mean. Every other class is a sign (the overlay's own
  // `signs[].type` names); the model's class list is the one place those names are decided.
  std::string light_class = "traffic_light";
  std::string pedestrian_class = "pedestrian";
  std::string car_class = "obstacle_car";
  double sign_height_m = 0.06;   ///< the printed face, 60 x 60 mm (organiser)
  double light_height_m = 0.24;  ///< the housing (organiser)
  VoteRule sign_rule{5, 3};
  VoteRule signal_rule{5, 3};
  VoteRule object_rule{3, 2};
  KnownSizeOptions known_size;
  LightOptions light;
  LidarOptions lidar;
};

struct FrameInput
{
  std::vector<Detected> detections;
  cv::Mat image;                          ///< BGR, the frame the detections came from
  std::optional<CameraGeometry> camera;   ///< absent: no calibration or transform for this frame
  std::optional<std::vector<BodyPoint>> scan;  ///< absent: no scan close enough in time
};

struct SignSeen
{
  std::string sign_class;
  double confidence = 0.0;
  int votes = 0;
  int window = 0;
  Placement placement;  ///< by known size; may be invalid
};

struct SignalSeen
{
  LightColour state = LightColour::Unknown;  ///< Unknown: a housing is in view but no state is confirmed
  double confidence = 0.0;
  int votes = 0;
  int window = 0;
  Placement placement;
  std::string reason;
};

enum class ObjectKind {Pedestrian, ObstacleCar};

struct ObjectSeen
{
  ObjectKind kind = ObjectKind::Pedestrian;
  double confidence = 0.0;
  int votes = 0;
  int window = 0;
  Placement placement;  ///< from the LiDAR; always valid (an unplaced object is not reported)
};

struct FrameResult
{
  std::vector<SignSeen> signs;
  std::vector<SignalSeen> signals;
  std::vector<ObjectSeen> objects;
  /// Confirmed pedestrians and cars left out because no LiDAR range could be placed, with why.
  std::vector<std::string> unplaced;
};

class ObservationPipeline
{
public:
  explicit ObservationPipeline(PipelineConfig config = {});

  /// Vote on this frame and place what is confirmed and in view. One call per processed detector
  /// message (an empty detection list is a frame too). Signs and objects are confirmed per class
  /// (one instance of a class at a time; documented limit), a light by the state it reads.
  FrameResult process(const FrameInput & frame);

  /// Forget the voting windows (a gap in the stream, a stale detector).
  void reset();

  const PipelineConfig & config() const {return config_;}

private:
  PipelineConfig config_;
  FrameVoter signs_;
  FrameVoter lights_;
  FrameVoter objects_;
};

}  // namespace uamc::observation
