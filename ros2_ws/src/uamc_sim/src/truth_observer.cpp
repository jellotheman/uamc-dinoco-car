#include "uamc_sim/truth_observer.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <utility>

#include <yaml-cpp/yaml.h>

#include "uamc_assessment/angle.hpp"
#include "uamc_course/route.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"

namespace uamc_sim
{

using uamc_assessment::wrap_angle;
using uamc_interfaces::msg::LandmarkEvent;

namespace
{

constexpr double kSignFaceZ = 0.20;  // the sign face centre, as drawn by the world writer
constexpr double kHeadZ = 0.12;      // the signal head's middle lamp
constexpr double kLaneHalfWidth = 0.175;

double number(const YAML::Node & node, const char * key)
{
  if (!node[key]) {
    throw std::runtime_error(std::string("missing key '") + key + "'");
  }
  return node[key].as<double>();
}

Pose2 pose_of(const YAML::Node & node)
{
  return {number(node, "x"), number(node, "y"), number(node, "yaw")};
}

double heading_cos(const Pose2 & car, double direction_yaw)
{
  return std::cos(wrap_angle(car.yaw - direction_yaw));
}

}  // namespace

CameraModel camera_from_profile(const YAML::Node & profile)
{
  CameraModel camera;
  camera.x_m = number(profile, "camera_x");
  camera.y_m = number(profile, "camera_y");
  camera.height_m = number(profile, "rear_axle_height") + number(profile, "camera_z");
  camera.pitch_rad = number(profile, "camera_pitch");
  camera.hfov_rad = number(profile, "camera_horizontal_fov");
  const double aspect = number(profile, "camera_height") / number(profile, "camera_width");
  camera.vfov_rad = 2.0 * std::atan(std::tan(camera.hfov_rad / 2.0) * aspect);
  return camera;
}

Vec3 camera_position(const CameraModel & camera, const Pose2 & car)
{
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  return {car.x + camera.x_m * c - camera.y_m * s, car.y + camera.x_m * s + camera.y_m * c,
    camera.height_m};
}

View view_of(const CameraModel & camera, const Pose2 & car, const Vec3 & point)
{
  const Vec3 lens = camera_position(camera, car);
  const double dx = point.x - lens.x;
  const double dy = point.y - lens.y;
  const double dz = point.z - lens.z;
  const double cy = std::cos(car.yaw);
  const double sy = std::sin(car.yaw);
  const double cp = std::cos(camera.pitch_rad);
  const double sp = std::sin(camera.pitch_rad);
  // Camera axes in the world: forward tilted down, left, and up.
  const double depth = dx * cy * cp + dy * sy * cp - dz * sp;
  const double left = -dx * sy + dy * cy;
  const double up = dx * cy * sp + dy * sy * sp + dz * cp;
  View view;
  view.range_m = std::hypot(dx, dy);
  view.in_fov = depth > camera.near_m &&
    std::abs(std::atan2(left, depth)) <= camera.hfov_rad / 2.0 &&
    std::abs(std::atan2(up, depth)) <= camera.vfov_rad / 2.0;
  return view;
}

bool faces_camera(
  const CameraModel & camera, const Pose2 & car, double x, double y, double face_yaw,
  double max_angle_rad)
{
  const Vec3 lens = camera_position(camera, car);
  const double wx = lens.x - x;
  const double wy = lens.y - y;
  const double length = std::hypot(wx, wy);
  if (length < 1e-9) {
    return true;
  }
  // The face looks along -x of the model, back at oncoming traffic.
  const double cosine = (-std::cos(face_yaw) * wx - std::sin(face_yaw) * wy) / length;
  return cosine >= std::cos(max_angle_rad);
}

BodyRelative body_relative(const Pose2 & car, double x, double y)
{
  const double dx = x - car.x;
  const double dy = y - car.y;
  const double c = std::cos(car.yaw);
  const double s = std::sin(car.yaw);
  BodyRelative rel;
  rel.ahead_m = dx * c + dy * s;
  rel.left_m = -dx * s + dy * c;
  rel.range_m = std::hypot(dx, dy);
  rel.bearing_rad = std::atan2(rel.left_m, rel.ahead_m);
  return rel;
}

double NoiseModel::gaussian(double sigma)
{
  if (!(sigma > 0.0)) {
    return 0.0;
  }
  return std::normal_distribution<double>(0.0, sigma)(engine_);
}

bool NoiseModel::dropped(double probability)
{
  if (!(probability > 0.0)) {
    return false;
  }
  if (probability >= 1.0) {
    return true;
  }
  return std::uniform_real_distribution<double>(0.0, 1.0)(engine_) < probability;
}

std::shared_ptr<const uamc_course::ArcLengthPath> plan_route(
  const uamc_course::CourseSnapshot & course, const std::string & start_id,
  const std::vector<std::string> & via, const std::string & to,
  std::vector<uamc_course::EdgeId> * edges)
{
  const uamc_course::StartPose * start = course.find_start(start_id);
  if (start == nullptr) {
    throw std::runtime_error("route: unknown start '" + start_id + "'");
  }
  uamc_course::RouteRequest request;
  request.from = start->node;
  request.via = via;
  request.to = to;
  request.blocked_edges = {};
  for (const auto id : course.active_closed_edges()) {
    request.blocked_edges.insert(id);
  }
  const auto planned = uamc_course::DijkstraRouteProvider().plan(course, request);
  if (!planned.ok()) {
    throw std::runtime_error("route: not planned: " + planned.detail);
  }
  const auto built = uamc_course::build_reference(course, planned.route.edges);
  if (!built.ok()) {
    std::string text = "route: reference refused:";
    for (const auto & refusal : built.refusals) {
      text += " [" + refusal.code + " " + refusal.message + "]";
    }
    throw std::runtime_error(text);
  }
  if (edges != nullptr) {
    *edges = planned.route.edges;
  }
  return std::make_shared<const uamc_course::ArcLengthPath>(*built.path);
}

TruthScene build_scene(
  const uamc_course::CourseSnapshot & course, const YAML::Node & index,
  const CameraModel & camera, std::shared_ptr<const uamc_course::ArcLengthPath> route,
  const ObserverConfig & config)
{
  TruthScene scene;
  scene.camera = camera;
  scene.route = route;
  const auto & overlay = course.overlay();

  // Along-route position of a point on a route edge (offset along the edge).
  auto on_route = [&](Landmark & landmark, uamc_course::EdgeId edge, double offset) {
      if (!route) {
        return;
      }
      if (const auto s = route->s_of_edge_offset(edge, offset)) {
        landmark.along_route_valid = true;
        landmark.edge_id = std::to_string(edge);
        landmark.s_m = *s;
        landmark.s_sigma_m = config.along_sigma_m;
      }
    };

  const auto section = [&](const char * key) {
      const YAML::Node node = index[key];
      if (!node.IsMap()) {
        throw std::runtime_error(std::string("world index has no '") + key + "' map");
      }
      return node;
    };

  const YAML::Node signs = section("signs");
  for (const auto & sign : overlay.signs) {
    if (!signs[sign.id]) {
      continue;  // not drawn in this section
    }
    const Pose2 pose = pose_of(signs[sign.id]);
    scene.signs.push_back({sign.id, sign.type, pose});
    Landmark landmark;
    landmark.id = sign.id;
    landmark.kind = LandmarkEvent::KIND_SIGN;
    landmark.pose = pose;
    landmark.sight = {pose.x, pose.y, kSignFaceZ};
    landmark.lateral_limit_m = config.abeam_limit_m;
    landmark.range_m = config.sign_range_m;
    landmark.needs_face = true;
    on_route(landmark, sign.edge, sign.offset_m);
    scene.landmarks.push_back(landmark);
  }

  const YAML::Node heads = section("signals");
  for (const auto & signal : overlay.signals) {
    if (!heads[signal.id]) {
      continue;
    }
    SignalHead head;
    head.id = signal.id;
    head.pose = pose_of(heads[signal.id]);
    for (const auto & movement : signal.movements) {
      head.movements.push_back(movement.id);
    }
    scene.heads.push_back(head);
  }

  const YAML::Node lines = section("stop_lines");
  for (const auto & line : overlay.stop_lines) {
    if (!lines[line.id]) {
      continue;
    }
    Landmark landmark;
    landmark.id = line.id;
    landmark.kind = LandmarkEvent::KIND_STOP_LINE;
    landmark.pose = pose_of(lines[line.id]);
    landmark.sight = {landmark.pose.x, landmark.pose.y, 0.0};
    landmark.lateral_limit_m = kLaneHalfWidth + config.footprint_half_width_m;
    landmark.range_m = config.landmark_range_m;
    on_route(landmark, line.edge, line.offset_m);
    scene.landmarks.push_back(landmark);
  }

  const YAML::Node walks = section("crosswalks");
  for (const auto & walk : overlay.crosswalks) {
    if (!walks[walk.id]) {
      continue;
    }
    const Pose2 centre = pose_of(walks[walk.id]);
    Landmark landmark;
    landmark.id = walk.id;
    landmark.kind = LandmarkEvent::KIND_CROSSWALK;
    // The reference is the near edge, where the car meets the stripes.
    landmark.pose = {centre.x - std::cos(centre.yaw) * walk.length_m / 2.0,
      centre.y - std::sin(centre.yaw) * walk.length_m / 2.0, centre.yaw};
    landmark.sight = {centre.x, centre.y, 0.0};
    landmark.lateral_limit_m = kLaneHalfWidth + config.footprint_half_width_m;
    landmark.range_m = config.landmark_range_m;
    on_route(landmark, walk.edge, walk.offset_m);
    scene.landmarks.push_back(landmark);
  }

  const YAML::Node bays = section("parking_bays");
  for (const auto & bay : overlay.parking_bays) {
    if (!bays[bay.id]) {
      continue;
    }
    const Pose2 centre = pose_of(bays[bay.id]);
    const double c = std::cos(centre.yaw);
    const double s = std::sin(centre.yaw);
    BayPlacement placement;
    placement.id = bay.id;
    placement.centre = centre;
    placement.samples.push_back({centre.x, centre.y, 0.0});
    for (const auto & corner : std::vector<std::pair<double, double>>{
        {-1, -1}, {1, -1}, {1, 1}, {-1, 1}}) {
      const double u = corner.first * bay.length_m / 2.0;
      const double v = corner.second * bay.width_m / 2.0;
      placement.samples.push_back({centre.x + u * c - v * s, centre.y + u * s + v * c, 0.0});
    }
    scene.bays.push_back(placement);
    Landmark landmark;
    landmark.id = bay.id;
    landmark.kind = LandmarkEvent::KIND_BAY;
    landmark.pose = centre;
    landmark.directional = false;
    landmark.sight = {centre.x, centre.y, 0.0};
    landmark.lateral_limit_m = config.abeam_limit_m;
    landmark.range_m = config.area_range_m;
    if (route) {
      for (const auto & span : route->spans()) {
        if (span.edge == bay.edge) {
          landmark.along_route_valid = true;
          landmark.edge_id = std::to_string(bay.edge);
          landmark.s_m = route->project(centre.x, centre.y, span.s_begin, span.s_end).s;
          landmark.s_sigma_m = config.along_sigma_m;
          break;
        }
      }
    }
    scene.landmarks.push_back(landmark);
  }

  for (const auto & zone : overlay.zones) {
    if (zone.polygon.empty()) {
      continue;  // edge-only zones (a bus lane) have no area to see
    }
    ZoneArea area;
    area.id = zone.id;
    double cx = 0.0;
    double cy = 0.0;
    for (const auto & p : zone.polygon) {
      area.samples.push_back({p.x, p.y, 0.0});
      cx += p.x;
      cy += p.y;
    }
    area.samples.push_back({cx / zone.polygon.size(), cy / zone.polygon.size(), 0.0});
    scene.zones.push_back(area);
  }
  return scene;
}

TruthObserver::TruthObserver(TruthScene scene, ObserverConfig config)
: scene_(std::move(scene)), config_(std::move(config)), noise_(config_.seed),
  state_(scene_.landmarks.size())
{
}

namespace
{

double coverage_of(
  const CameraModel & camera, const Pose2 & car, const std::vector<Vec3> & samples, double range)
{
  int seen = 0;
  for (const auto & point : samples) {
    const View view = view_of(camera, car, point);
    if (view.in_fov && view.range_m <= range) {
      ++seen;
    }
  }
  return samples.empty() ? 0.0 : static_cast<double>(seen) / static_cast<double>(samples.size());
}

}  // namespace

Observations TruthObserver::observe(const Pose2 & car)
{
  Observations out;
  const CameraModel & camera = scene_.camera;

  for (const auto & sign : scene_.signs) {
    const View view = view_of(camera, car, {sign.pose.x, sign.pose.y, kSignFaceZ});
    if (!view.in_fov || view.range_m > config_.sign_range_m ||
      !faces_camera(camera, car, sign.pose.x, sign.pose.y, sign.pose.yaw, config_.max_view_angle_rad))
    {
      continue;
    }
    if (noise_.dropped(config_.dropout_probability)) {
      continue;
    }
    const BodyRelative rel = body_relative(car, sign.pose.x, sign.pose.y);
    out.signs.push_back({sign.id, sign.sign_class, rel.range_m + noise_.gaussian(config_.range_sigma_m),
        rel.bearing_rad + noise_.gaussian(config_.bearing_sigma_rad)});
  }

  for (const auto & head : scene_.heads) {
    const View view = view_of(camera, car, {head.pose.x, head.pose.y, kHeadZ});
    if (!view.in_fov || view.range_m > config_.signal_range_m ||
      !faces_camera(camera, car, head.pose.x, head.pose.y, head.pose.yaw, config_.max_view_angle_rad))
    {
      continue;
    }
    if (noise_.dropped(config_.dropout_probability)) {
      continue;
    }
    out.signal_heads.push_back(head.id);
  }

  for (const auto & bay : scene_.bays) {
    const double coverage = coverage_of(camera, car, bay.samples, config_.area_range_m);
    if (coverage <= 0.0 || noise_.dropped(config_.dropout_probability)) {
      continue;
    }
    const BodyRelative rel = body_relative(car, bay.centre.x, bay.centre.y);
    out.bays.push_back({bay.id, config_.occupied_bays.count(bay.id) > 0, coverage,
        {rel.ahead_m, rel.left_m, wrap_angle(bay.centre.yaw - car.yaw)}});
  }

  for (const auto & zone : scene_.zones) {
    const double coverage = coverage_of(camera, car, zone.samples, config_.area_range_m);
    if (coverage <= 0.0 || noise_.dropped(config_.dropout_probability)) {
      continue;
    }
    out.zones.push_back({zone.id, config_.occupied_zones.count(zone.id) > 0, coverage});
  }

  for (std::size_t i = 0; i < scene_.landmarks.size(); ++i) {
    const Landmark & landmark = scene_.landmarks[i];
    LandmarkState & state = state_[i];
    const BodyRelative rel = body_relative(car, landmark.pose.x, landmark.pose.y);
    const bool aligned = !landmark.directional || heading_cos(car, landmark.pose.yaw) > 0.0;
    const View view = view_of(camera, car, landmark.sight);
    const bool visible = aligned && view.in_fov && view.range_m <= landmark.range_m &&
      (!landmark.needs_face ||
      faces_camera(camera, car, landmark.pose.x, landmark.pose.y, landmark.pose.yaw,
      config_.max_view_angle_rad));

    auto make = [&](bool crossed) {
        LandmarkSeen seen;
        seen.landmark_id = landmark.id;
        seen.kind = landmark.kind;
        seen.crossed = crossed;
        const double along_error = noise_.gaussian(config_.along_sigma_m);
        seen.ahead_m = crossed ? 0.0 : rel.ahead_m + along_error;
        seen.lateral_m = rel.left_m;
        seen.yaw_rad = wrap_angle(landmark.pose.yaw - car.yaw);
        seen.along_route_valid = landmark.along_route_valid;
        seen.edge_id = landmark.edge_id;
        seen.s_m = landmark.s_m + along_error;
        return seen;
      };

    if (visible && !state.visible && !noise_.dropped(config_.event_dropout_probability)) {
      out.landmarks.push_back(make(false));
    }
    state.visible = visible;

    if (rel.ahead_m > config_.rearm_distance_m) {
      state.armed = true;
    }
    if (previous_ && state.armed && rel.ahead_m <= 0.0 && aligned &&
      std::abs(rel.left_m) <= landmark.lateral_limit_m &&
      body_relative(*previous_, landmark.pose.x, landmark.pose.y).ahead_m > 0.0)
    {
      state.armed = false;
      if (!noise_.dropped(config_.event_dropout_probability)) {
        out.landmarks.push_back(make(true));
      }
    }
  }
  previous_ = car;
  return out;
}

}  // namespace uamc_sim
