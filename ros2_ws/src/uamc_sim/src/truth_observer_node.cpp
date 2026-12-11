// Sim-only truth observer node (Increment 3, D11). Publishes the typed observations the real
// detectors will publish, computed from the simulator's true car pose, with stated noise.
// It refuses to start unless the session file says "Simulation".
#include <cmath>
#include <deque>
#include <fstream>
#include <functional>
#include <memory>
#include <optional>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "rclcpp/rclcpp.hpp"
#include "uamc_assessment/angle.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/snapshot.hpp"
#include "uamc_interfaces/msg/bay_observation.hpp"
#include "uamc_interfaces/msg/landmark_event.hpp"
#include "uamc_interfaces/msg/observation_meta.hpp"
#include "uamc_interfaces/msg/route_progress.hpp"
#include "uamc_interfaces/msg/signal_observation.hpp"
#include "uamc_interfaces/msg/sign_observation.hpp"
#include "uamc_interfaces/msg/zone_observation.hpp"
#include "uamc_sim/session_guard.hpp"
#include "uamc_sim/truth_observer.hpp"

namespace
{

using uamc_interfaces::msg::BayObservation;
using uamc_interfaces::msg::BayState;
using uamc_interfaces::msg::LandmarkEvent;
using uamc_interfaces::msg::ObservationMeta;
using uamc_interfaces::msg::SignalObservation;
using uamc_interfaces::msg::SignalState;
using uamc_interfaces::msg::SignInstance;
using uamc_interfaces::msg::SignObservation;
using uamc_interfaces::msg::ZoneObservation;
using uamc_interfaces::msg::ZoneState;

constexpr char kSourceId[] = "truth_observer";
constexpr char kFrame[] = "base_link";

class TruthObserverNode : public rclcpp::Node
{
public:
  TruthObserverNode()
  : Node("truth_observer")
  {
    const auto text = [this](const char * name) {
        return declare_parameter<std::string>(name, "");
      };
    const std::string session = text("session_file");
    if (const std::string refusal = uamc_sim::sim_session_file_refusal(session); !refusal.empty()) {
      throw std::runtime_error("truth observer refuses to start: " + refusal);
    }
    if (!get_parameter("use_sim_time").as_bool()) {
      throw std::runtime_error("truth observer refuses to start: it needs use_sim_time");
    }
    const std::string graph = text("graph_file");
    const std::string overlay = text("overlay_file");
    const std::string manifest_path = text("scene_manifest");
    const std::string index_path = text("world_index");
    const std::string profile_path = text("profile_file");

    uamc_sim::ObserverConfig config;
    config.sign_range_m = declare_parameter("sign_range_m", config.sign_range_m);
    config.signal_range_m = declare_parameter("signal_range_m", config.signal_range_m);
    config.landmark_range_m = declare_parameter("landmark_range_m", config.landmark_range_m);
    config.area_range_m = declare_parameter("area_range_m", config.area_range_m);
    config.max_view_angle_rad = declare_parameter("max_view_angle_rad", config.max_view_angle_rad);
    config.range_sigma_m = declare_parameter("range_sigma_m", config.range_sigma_m);
    config.bearing_sigma_rad = declare_parameter("bearing_sigma_rad", config.bearing_sigma_rad);
    config.along_sigma_m = declare_parameter("along_sigma_m", config.along_sigma_m);
    config.dropout_probability = declare_parameter("dropout_probability", config.dropout_probability);
    config.event_dropout_probability = declare_parameter(
      "event_dropout_probability", config.event_dropout_probability);
    config.seed = static_cast<std::uint64_t>(declare_parameter<int64_t>("seed", 1));
    const auto bays = declare_parameter("occupied_bays", std::vector<std::string>{});
    const auto zones = declare_parameter("occupied_zones", std::vector<std::string>{});
    config.occupied_bays.insert(bays.begin(), bays.end());
    config.occupied_zones.insert(zones.begin(), zones.end());
    latency_s_ = declare_parameter("latency_s", 0.10);
    const double rate_hz = declare_parameter("rate_hz", 10.0);
    if (!(rate_hz > 0.0) || latency_s_ < 0.0) {
      throw std::runtime_error("rate_hz must be positive and latency_s not negative");
    }

    const YAML::Node profile = YAML::LoadFile(profile_path);
    config.footprint_half_width_m = profile["footprint_half_width"].as<double>();
    const auto camera = uamc_sim::camera_from_profile(profile);
    const auto course = uamc_course::CourseSnapshot::build(
      uamc_course::load_graphml_file(graph), uamc_course::load_overlay_file(overlay));
    const YAML::Node manifest = YAML::LoadFile(manifest_path);
    std::shared_ptr<const uamc_course::ArcLengthPath> route;
    if (manifest["route"]) {
      route = uamc_sim::plan_route(
        *course, manifest["start"].as<std::string>(),
        manifest["route"]["via"].as<std::vector<std::string>>(),
        manifest["route"]["to"].as<std::string>());
    }
    route_ = route;
    observer_ = std::make_unique<uamc_sim::TruthObserver>(
      uamc_sim::build_scene(*course, YAML::LoadFile(index_path), camera, route, config), config);
    signs_ = create_publisher<SignObservation>("/perception/signs", 10);
    signals_ = create_publisher<SignalObservation>("/perception/signals", 10);
    bays_ = create_publisher<BayObservation>("/perception/bays", 10);
    zones_ = create_publisher<ZoneObservation>("/perception/zones", 10);
    landmarks_ = create_publisher<LandmarkEvent>("/perception/landmarks", 20);
    route_truth_ = create_publisher<uamc_interfaces::msg::RouteProgress>("/sim/route_truth", 20);
    pose_sub_ = create_subscription<geometry_msgs::msg::PoseStamped>(
      "/sim/truth", 10, [this](geometry_msgs::msg::PoseStamped::ConstSharedPtr m) {pose_ = *m;});
    truth_sub_ = create_subscription<SignalObservation>(
      "/sim/signal_truth", 10, [this](SignalObservation::ConstSharedPtr m) {lamps_ = *m;});
    tick_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / rate_hz), [this]() {tick();});
    flush_timer_ = create_wall_timer(std::chrono::milliseconds(10), [this]() {flush();});
    RCLCPP_INFO(
      get_logger(),
      "Truth observer (SIMULATION ONLY, source=truth): route %s, seed %lu, dropout %.3f, "
      "range sigma %.3f m, bearing sigma %.3f rad, along sigma %.3f m, latency %.2f s",
      route ? "planned" : "none", config.seed, config.dropout_probability, config.range_sigma_m,
      config.bearing_sigma_rad, config.along_sigma_m, latency_s_);
  }

private:
  ObservationMeta meta() const
  {
    ObservationMeta m;
    m.source = ObservationMeta::SOURCE_TRUTH;
    m.source_id = kSourceId;
    m.valid = true;
    return m;
  }

  std_msgs::msg::Header header(const builtin_interfaces::msg::Time & stamp) const
  {
    std_msgs::msg::Header h;
    h.stamp = stamp;
    h.frame_id = kFrame;
    return h;
  }

  void later(std::function<void()> publish, const builtin_interfaces::msg::Time & stamp)
  {
    const int64_t release = rclcpp::Time(stamp).nanoseconds() +
      static_cast<int64_t>(latency_s_ * 1e9);
    pending_.emplace_back(release, std::move(publish));
  }

  void flush()
  {
    const int64_t now = get_clock()->now().nanoseconds();
    while (!pending_.empty() && pending_.front().first <= now) {
      pending_.front().second();
      pending_.pop_front();
    }
  }

  // The car's true place on the route (sim only, for scoring a localizer): T2's projection of the
  // true pose, tracked in a window so a route that passes a spot twice stays on the right pass.
  void publish_route_truth(const uamc_sim::Pose2 & car, const builtin_interfaces::msg::Time & stamp)
  {
    if (!route_) {
      return;
    }
    auto projection = route_->project(
      car.x, car.y, truth_s_ ? *truth_s_ - 0.5 : 0.0, truth_s_ ? *truth_s_ + 1.0 : 3.0);
    if (projection.distance > 1.0) {
      projection = route_->project(car.x, car.y);
    }
    truth_s_ = projection.s;
    uamc_interfaces::msg::RouteProgress out;
    out.header.stamp = stamp;
    out.header.frame_id = "map";
    out.route_id = "route";
    out.route_s_m = projection.s;
    if (const auto edge = route_->edge_offset_of_s(projection.s)) {
      out.edge_id = std::to_string(edge->first);
      out.s_m = edge->second;
    }
    out.d_valid = out.psi_valid = true;
    out.d_m = projection.d;
    out.psi_rad = uamc_assessment::wrap_angle(car.yaw - projection.psi);
    out.status = uamc_interfaces::msg::RouteProgress::LOCALISED;
    out.reason = "simulator truth";
    route_truth_->publish(out);
  }

  void tick()
  {
    if (!pose_ || (last_stamp_ && rclcpp::Time(pose_->header.stamp) <= *last_stamp_)) {
      return;  // no pose yet, or the clock has not advanced
    }
    last_stamp_ = rclcpp::Time(pose_->header.stamp);
    const auto & q = pose_->pose.orientation;
    const uamc_sim::Pose2 car{pose_->pose.position.x, pose_->pose.position.y,
      uamc_assessment::yaw_from_quaternion(q.x, q.y, q.z, q.w)};
    publish_route_truth(car, pose_->header.stamp);
    const auto seen = observer_->observe(car);
    const auto stamp = pose_->header.stamp;
    const auto & config = observer_->config();

    SignObservation signs;
    signs.header = header(stamp);
    signs.meta = meta();
    for (const auto & s : seen.signs) {
      SignInstance item;
      item.sign_class = s.sign_class;
      item.landmark_id = s.sign_id;
      item.confidence = 1.0F;
      item.votes = 1;
      item.vote_window = 1;
      item.range_valid = true;
      item.range_m = s.range_m;
      item.range_variance_m2 = config.range_sigma_m * config.range_sigma_m;
      item.bearing_rad = s.bearing_rad;
      signs.signs.push_back(item);
    }
    later([this, signs]() {signs_->publish(signs);}, stamp);

    SignalObservation signals;
    signals.header = header(stamp);
    signals.meta = meta();
    for (const auto & id : seen.signal_heads) {
      for (const auto & head : observer_->scene().heads) {
        if (head.id != id) {
          continue;
        }
        for (const auto & movement : head.movements) {
          SignalState state;
          state.movement_id = movement;
          state.signal_id = id;
          state.state = SignalState::UNKNOWN;
          state.confidence = 1.0F;
          if (lamps_) {
            for (const auto & lit : lamps_->signals) {
              if (lit.movement_id == movement) {
                state.state = lit.state;
                state.state_since = lit.state_since;
              }
            }
          }
          signals.signals.push_back(state);
        }
      }
    }
    later([this, signals]() {signals_->publish(signals);}, stamp);

    BayObservation bays;
    bays.header = header(stamp);
    bays.meta = meta();
    for (const auto & b : seen.bays) {
      BayState item;
      item.bay_id = b.bay_id;
      item.occupancy = b.occupied ? BayState::OCCUPIED : BayState::FREE;
      item.confidence = 1.0F;
      item.coverage = static_cast<float>(b.coverage);
      item.pose_valid = true;
      item.pose.pose.position.x = b.relative.x;
      item.pose.pose.position.y = b.relative.y;
      item.pose.pose.orientation.z = std::sin(b.relative.yaw / 2.0);
      item.pose.pose.orientation.w = std::cos(b.relative.yaw / 2.0);
      bays.bays.push_back(item);
    }
    later([this, bays]() {bays_->publish(bays);}, stamp);

    ZoneObservation zones;
    zones.header = header(stamp);
    zones.meta = meta();
    for (const auto & z : seen.zones) {
      ZoneState item;
      item.zone_id = z.zone_id;
      item.occupancy = z.occupied ? ZoneState::OCCUPIED : ZoneState::CLEAR;
      item.confidence = 1.0F;
      item.coverage = static_cast<float>(z.coverage);
      zones.zones.push_back(item);
    }
    later([this, zones]() {zones_->publish(zones);}, stamp);

    for (const auto & l : seen.landmarks) {
      LandmarkEvent event;
      event.header = header(stamp);
      event.landmark_id = l.landmark_id;
      event.kind = l.kind;
      event.event = l.crossed ? LandmarkEvent::EVENT_CROSSED : LandmarkEvent::EVENT_OBSERVED;
      event.meta = meta();
      event.ahead_valid = true;
      event.ahead_m = l.ahead_m;
      event.lateral_m = l.lateral_m;
      event.yaw_rad = l.yaw_rad;
      event.ahead_variance_m2 = config.along_sigma_m * config.along_sigma_m;
      event.along_route_valid = l.along_route_valid;
      event.edge_id = l.edge_id;
      event.s_m = l.s_m;
      event.s_variance_m2 = config.along_sigma_m * config.along_sigma_m;
      event.confidence = 1.0F;
      later([this, event]() {landmarks_->publish(event);}, stamp);
    }
  }

  std::unique_ptr<uamc_sim::TruthObserver> observer_;
  double latency_s_ = 0.0;
  std::optional<geometry_msgs::msg::PoseStamped> pose_;
  std::optional<SignalObservation> lamps_;
  std::optional<rclcpp::Time> last_stamp_;
  std::deque<std::pair<int64_t, std::function<void()>>> pending_;
  rclcpp::Publisher<SignObservation>::SharedPtr signs_;
  rclcpp::Publisher<SignalObservation>::SharedPtr signals_;
  rclcpp::Publisher<BayObservation>::SharedPtr bays_;
  rclcpp::Publisher<ZoneObservation>::SharedPtr zones_;
  rclcpp::Publisher<LandmarkEvent>::SharedPtr landmarks_;
  rclcpp::Publisher<uamc_interfaces::msg::RouteProgress>::SharedPtr route_truth_;
  std::shared_ptr<const uamc_course::ArcLengthPath> route_;
  std::optional<double> truth_s_;
  rclcpp::Subscription<geometry_msgs::msg::PoseStamped>::SharedPtr pose_sub_;
  rclcpp::Subscription<SignalObservation>::SharedPtr truth_sub_;
  rclcpp::TimerBase::SharedPtr tick_timer_;
  rclcpp::TimerBase::SharedPtr flush_timer_;
};

}  // namespace

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  int code = 0;
  try {
    rclcpp::spin(std::make_shared<TruthObserverNode>());
  } catch (const std::exception & error) {
    RCLCPP_FATAL(rclcpp::get_logger("truth_observer"), "%s", error.what());
    code = 1;
  }
  rclcpp::shutdown();
  return code;
}
