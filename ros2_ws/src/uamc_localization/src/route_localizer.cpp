#include "uamc_localization/route_localizer.hpp"

#include <algorithm>
#include <cmath>
#include <cstdarg>
#include <cstdio>
#include <limits>
#include <utility>

#include "uamc_assessment/angle.hpp"

namespace uamc_localization
{
namespace
{
using uamc_assessment::wrap_angle;

std::string format(const char * pattern, ...) __attribute__((format(printf, 1, 2)));

std::string format(const char * pattern, ...)
{
  char buffer[256];
  va_list args;
  va_start(args, pattern);
  std::vsnprintf(buffer, sizeof(buffer), pattern, args);
  va_end(args);
  return buffer;
}

// A line across the lane (as against a sign or bay beside it) also fixes the sideways offset.
bool line_like(uamc_course::LandmarkKind kind)
{
  return kind == uamc_course::LandmarkKind::StopLine || kind == uamc_course::LandmarkKind::Crosswalk;
}
}  // namespace

const char * to_string(Status status)
{
  switch (status) {
    case Status::Uninitialised: return "uninitialised";
    case Status::Acquiring: return "acquiring";
    case Status::Localised: return "localised";
    case Status::DeadReckoning: return "dead reckoning";
    case Status::Lost: return "lost";
  }
  return "";
}

const char * to_string(SnapOutcome outcome)
{
  switch (outcome) {
    case SnapOutcome::Accepted: return "accepted";
    case SnapOutcome::Rejected: return "rejected";
    case SnapOutcome::Ignored: return "ignored";
  }
  return "";
}

LandmarkIndex::LandmarkIndex(
  const uamc_course::CourseSnapshot & course, const uamc_course::ArcLengthPath & path)
{
  // Positions come from the course, never from a report: a source that states none (the lane
  // image, a detector) snaps the same way as the truth observer, which does.
  for (const auto & landmark : course.landmarks()) {
    entries_[landmark.id] = {
      landmark.kind, path.s_of_edge_offset(landmark.edge, landmark.offset_m), landmark.yaw_rad};
  }
}

const LandmarkIndex::Entry * LandmarkIndex::find(const std::string & id) const
{
  const auto found = entries_.find(id);
  return found == entries_.end() ? nullptr : &found->second;
}

LandmarkGap longest_landmark_gap(const LandmarkIndex & index, double route_length_m)
{
  std::vector<double> bounds{0.0, route_length_m};
  for (const auto & [id, entry] : index.entries()) {
    bounds.insert(bounds.end(), entry.s_m.begin(), entry.s_m.end());
  }
  std::sort(bounds.begin(), bounds.end());
  LandmarkGap longest{0.0, 0.0};
  for (std::size_t i = 1; i < bounds.size(); ++i) {
    if (bounds[i] - bounds[i - 1] > longest.length_m()) {
      longest = {bounds[i - 1], bounds[i]};
    }
  }
  return longest;
}

RouteLocalizer::RouteLocalizer(
  std::shared_ptr<const uamc_course::CourseSnapshot> course,
  std::shared_ptr<const uamc_course::ArcLengthPath> path, LocalizerConfig config)
: course_(std::move(course)), path_(std::move(path)), config_(config), index_(*course_, *path_)
{
}

std::string RouteLocalizer::start(const uamc_course::StartPose & start)
{
  started_ = false;
  lost_ = false;
  last_.reset();
  map_from_odom_.reset();
  target_.reset();
  blend_travel_m_ = 0.0;
  history_.clear();
  records_.clear();
  correction_.reset();
  accepted_ = rejected_ = consecutive_rejections_ = 0;
  last_reason_.clear();
  travel_ = 0.0;
  travel_at_correction_ = 0.0;
  lane_travel_at_.reset();

  // The first pass of the route through the start: a route may use the same spot twice, and the
  // run begins at its first pass.
  const auto & points = path_->points();
  std::optional<std::size_t> first;
  double nearest = std::numeric_limits<double>::infinity();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const double distance = std::hypot(points[i].x - start.x, points[i].y - start.y);
    nearest = std::min(nearest, distance);
    if (distance <= config_.max_start_offset_m) {
      first = i;
      break;
    }
  }
  if (!first) {
    return format(
      "declared start '%s' is %.2f m from the route (limit %.2f m)", start.id.c_str(), nearest,
      config_.max_start_offset_m);
  }
  const auto projection = path_->project(
    start.x, start.y, points[*first].s - 0.5, points[*first].s + 0.5);
  const double yaw_error = wrap_angle(start.yaw_rad - projection.psi);
  if (std::fabs(yaw_error) > config_.start_yaw_tolerance_rad) {
    return format(
      "declared start '%s' heads %.2f rad off the route (limit %.2f rad)", start.id.c_str(),
      yaw_error, config_.start_yaw_tolerance_rad);
  }
  s_ = projection.s;
  d_ = projection.d;
  psi_ = yaw_error;
  lateral_valid_ = true;
  lateral_travel_ = 0.0;
  sigma_corrected_ = config_.start_sigma_m;
  started_ = true;
  return {};
}

void RouteLocalizer::update_odometry(const OdomSample & sample)
{
  if (!started_) {return;}
  if (!last_) {
    last_ = sample;
    history_.push_back({sample.stamp_ns, s_, d_, psi_, travel_});
    anchor_map_from_odom();
    return;
  }
  if (sample.stamp_ns <= last_->stamp_ns) {return;}
  const double dyaw = wrap_angle(sample.yaw - last_->yaw);
  const double heading = last_->yaw + dyaw / 2.0;
  // Signed distance the rear axle moved along its heading (negative when reversing).
  const double ell = (sample.x - last_->x) * std::cos(heading) + (sample.y - last_->y) * std::sin(heading);
  double ds = ell;
  if (lateral_valid_) {
    const double kappa = path_->at(s_).curvature;
    const double psi_mid = psi_ + dyaw / 2.0;
    ds = ell * std::cos(psi_mid) / std::max(0.25, 1.0 - kappa * d_);
    d_ += ell * std::sin(psi_mid);
    psi_ = wrap_angle(psi_ + dyaw - kappa * ds);
    lateral_travel_ += std::fabs(ell);
    if (lateral_travel_ > config_.lateral_valid_travel_m) {
      lateral_valid_ = false;
      d_ = 0.0;
      psi_ = 0.0;
    }
  }
  s_ = std::clamp(s_ + ds, 0.0, path_->length());
  travel_ += std::fabs(ell);
  advance_blend(std::fabs(ell));
  last_ = sample;
  history_.push_back({sample.stamp_ns, s_, d_, psi_, travel_});
  const auto horizon = static_cast<std::int64_t>(config_.history_s * 1e9);
  while (history_.size() > 2 && history_.front().stamp_ns < sample.stamp_ns - horizon) {
    history_.pop_front();
  }
}

RouteLocalizer::HistoryEntry RouteLocalizer::history_at(std::int64_t stamp_ns) const
{
  if (history_.empty()) {return {stamp_ns, s_, d_, psi_, travel_};}
  if (stamp_ns <= history_.front().stamp_ns) {return history_.front();}
  if (stamp_ns >= history_.back().stamp_ns) {return history_.back();}
  const auto after = std::lower_bound(
    history_.begin(), history_.end(), stamp_ns,
    [](const HistoryEntry & entry, std::int64_t stamp) {return entry.stamp_ns < stamp;});
  const auto & b = *after;
  const auto & a = *(after - 1);
  const double f = static_cast<double>(stamp_ns - a.stamp_ns) / static_cast<double>(b.stamp_ns - a.stamp_ns);
  return {stamp_ns, a.s + f * (b.s - a.s), a.d + f * (b.d - a.d), a.psi + f * (b.psi - a.psi),
    a.travel + f * (b.travel - a.travel)};
}

double RouteLocalizer::sigma_at_travel(double travel) const
{
  const double since = std::max(0.0, travel - travel_at_correction_);
  const double grown = config_.odom_scale_sigma * since;
  return std::sqrt(sigma_corrected_ * sigma_corrected_ + grown * grown);
}

SnapRecord RouteLocalizer::snap(const LandmarkObservation & observation)
{
  SnapRecord record;
  record.stamp_ns = observation.stamp_ns;
  record.landmark_id = observation.landmark_id;
  auto ignore = [&](const std::string & why) {
      record.outcome = SnapOutcome::Ignored;
      record.detail = why;
      records_.push_back(record);
      return record;
    };
  if (!started_) {return ignore("no declared start");}
  if (!last_) {return ignore("no odometry yet");}
  if (frozen_) {return ignore("corrections are frozen");}
  if (!observation.valid) {return ignore("the source marked the observation invalid");}
  if (observation.landmark_id.empty()) {return ignore("the source named no landmark");}
  if (!observation.crossed && !observation.ahead_valid) {return ignore("no distance to the landmark");}
  const auto * landmark = index_.find(observation.landmark_id);
  if (landmark == nullptr) {return ignore("not an overlay landmark");}
  if (landmark->s_m.empty()) {return ignore("the landmark is not on this route");}

  const HistoryEntry at = history_at(observation.stamp_ns);
  auto route_turn = [this](double from, double to) {
      const double a = std::clamp(std::min(from, to), 0.0, path_->length());
      const double b = std::clamp(std::max(from, to), 0.0, path_->length());
      constexpr double kStep = 0.02;
      double turn = 0.0;
      for (double s = a; s < b; s += kStep) {
        turn += std::fabs(path_->at(s).curvature) * std::min(kStep, b - s);
      }
      return turn;
    };
  const double ahead = observation.ahead_valid ? observation.ahead_m : 0.0;
  // A line across the lane also fixes the heading and the sideways offset: the car relative to
  // the landmark point, in the path's frame (the point is on the lane centre).
  const bool lateral = line_like(landmark->kind) && std::isfinite(observation.yaw_rad) &&
    std::isfinite(observation.lateral_m) && std::fabs(observation.yaw_rad) < 0.8;
  // The report gives the line's yaw relative to the car; the line is drawn at its own heading,
  // which need not be the route's where the car is (T12: `sl_junction_south` is 0.054 rad off).
  const double s_car = uamc_course::nearest_pass(landmark->s_m, at.s + ahead) - ahead;
  const double psi_measured = lateral ? wrap_angle(
    landmark->yaw_rad - observation.yaw_rad - path_->at(std::clamp(s_car, 0.0, path_->length())).yaw) :
    0.0;
  const double along_back = ahead * std::cos(psi_measured) -
    (lateral ? observation.lateral_m * std::sin(psi_measured) : 0.0);

  // A route can drive a landmark's edge twice: take the pass nearest the estimate.
  const double pass = uamc_course::nearest_pass(landmark->s_m, at.s + along_back);
  // A landmark seen ahead round a bend: its distance along the car's heading cuts the curve, so it is
  // not a distance along the route (T8g: from inside the junction the east road's crosswalk was 1.59 m
  // away in a straight line and 2.06 m along the route, and the crosswalk sign likewise). Wait for a
  // sighting from the straight or the crossing.
  if (!observation.crossed && route_turn(at.s, pass) > config_.max_sighting_turn_rad) {
    return ignore("the route bends between the car and the landmark");
  }
  const double innovation = pass - along_back - at.s;
  double variance = observation.ahead_variance_m2 > 0.0 ?
    observation.ahead_variance_m2 : config_.default_ahead_sigma_m * config_.default_ahead_sigma_m;
  // A sign or bay stands beside the lane: its distance ahead along the car's heading is not the
  // distance along the route (the heading differs from the path's in a curve, and the sideways
  // offset is not known), so such a snap is a coarser measurement than a line across the lane.
  if (!line_like(landmark->kind)) {
    variance += config_.beside_lane_sigma_m * config_.beside_lane_sigma_m;
  }
  const double sigma = sigma_at_travel(at.travel);
  const double p = sigma * sigma;
  const double gate = std::clamp(
    config_.gate_sigmas * std::sqrt(p + variance), config_.min_gate_m, config_.max_gate_m);
  record.innovation_m = innovation;
  record.gate_m = gate;

  if (std::fabs(innovation) > gate) {
    record.outcome = SnapOutcome::Rejected;
    record.detail = format(
      "snap to '%s' rejected: it puts the car %.2f m from the estimate, beyond the %.2f m gate",
      observation.landmark_id.c_str(), innovation, gate);
    ++rejected_;
    ++consecutive_rejections_;
    last_reason_ = record.detail;
    if (accepted_ == 0 || consecutive_rejections_ >= config_.lost_after_rejections) {
      lost_ = true;
    }
    records_.push_back(record);
    return record;
  }

  // A sign or bay beside the lane measures `s` only. With no measured offset, keep the car's
  // current offset and heading in the map frame (the estimate's frame composed with the latest
  // odometry) instead of putting it on the route centre: during a bypass the car is deliberately
  // beside its lane, and assuming it was not rotated the map frame (T12 obstruction).
  double keep_d = 0.0;
  double keep_psi = 0.0;
  if (!line_like(landmark->kind) && !lateral_valid_ && target_) {
    const double c = std::cos(target_->yaw);
    const double si = std::sin(target_->yaw);
    const double x = target_->x + c * last_->x - si * last_->y;
    const double y = target_->y + si * last_->x + c * last_->y;
    const auto now = path_->project(x, y, s_ - 0.5, s_ + 0.5);
    keep_d = now.d;
    keep_psi = wrap_angle(target_->yaw + last_->yaw - now.psi);
  }

  const double gain = p / (p + variance);
  const double delta = gain * innovation;
  const double before = s_;
  s_ = std::clamp(s_ + delta, 0.0, path_->length());
  const double applied = s_ - before;
  for (auto & entry : history_) {
    if (entry.stamp_ns >= observation.stamp_ns) {
      entry.s = std::clamp(entry.s + applied, 0.0, path_->length());
    }
  }
  sigma_corrected_ = std::max(config_.min_sigma_m, std::sqrt((1.0 - gain) * p));
  travel_at_correction_ = at.travel;
  if (lateral) {
    const double d_at = -(ahead * std::sin(psi_measured) + observation.lateral_m * std::cos(psi_measured));
    d_ = d_at + (lateral_valid_ ? d_ - at.d : 0.0);
    psi_ = wrap_angle(psi_measured + (lateral_valid_ ? psi_ - at.psi : 0.0));
    lateral_valid_ = true;
    lateral_travel_ = std::max(0.0, travel_ - at.travel);
  }
  anchor_map_from_odom(keep_d, keep_psi);
  correction_ = Correction{last_->stamp_ns, std::fabs(applied), observation.landmark_id};
  ++accepted_;
  consecutive_rejections_ = 0;
  lost_ = false;
  last_reason_.clear();
  record.outcome = SnapOutcome::Accepted;
  record.applied_m = applied;
  record.detail = format("snap to '%s' applied (%.3f m)", observation.landmark_id.c_str(), applied);
  records_.push_back(record);
  return record;
}

std::optional<LaneOffset> lane_offset_from_points(
  const std::vector<std::pair<double, double>> & points, std::int64_t stamp_ns)
{
  double n = 0.0, sx = 0.0, sy = 0.0, sxx = 0.0, sxy = 0.0;
  for (const auto & [x, y] : points) {
    if (x <= 0.0 || x > 0.8) {continue;}
    n += 1.0;
    sx += x;
    sy += y;
    sxx += x * x;
    sxy += x * y;
  }
  if (n < 5.0) {return std::nullopt;}
  const double denominator = n * sxx - sx * sx;
  if (denominator < 1e-9) {return std::nullopt;}
  const double b = (n * sxy - sx * sy) / denominator;
  const double c = (sy - b * sx) / n;
  const double theta = std::atan(b);
  return LaneOffset{stamp_ns, -c * std::cos(theta), -theta};
}

bool RouteLocalizer::observe_lane(const LaneOffset & lane)
{
  if (!started_ || !last_ || frozen_ || lost_) {return false;}
  const Status now = status();
  if (now != Status::Acquiring && now != Status::Localised) {return false;}
  const bool on_span = std::any_of(lane_spans_.begin(), lane_spans_.end(), [this](const auto & span) {
        return s_ >= span.begin_s_m && s_ <= span.end_s_m;
      });
  if (!on_span || std::fabs(lane.d_m) > config_.lane_max_offset_m ||
    std::fabs(lane.psi_rad) > config_.lane_max_heading_rad ||
    static_cast<double>(last_->stamp_ns - lane.stamp_ns) > config_.lane_max_age_s * 1e9 ||
    (lane_travel_at_ && travel_ - *lane_travel_at_ < config_.lane_every_m))
  {
    return false;
  }
  d_ = lane.d_m;
  psi_ = lane.psi_rad;
  lateral_valid_ = true;
  lateral_travel_ = 0.0;
  lane_travel_at_ = travel_;
  anchor_map_from_odom();
  return true;
}

Status RouteLocalizer::status() const
{
  if (!started_) {return Status::Uninitialised;}
  if (lost_) {return Status::Lost;}
  if (accepted_ == 0) {return Status::Acquiring;}
  if (travel_ - travel_at_correction_ > config_.dead_reckoning_after_m) {return Status::DeadReckoning;}
  return Status::Localised;
}

Progress RouteLocalizer::progress() const
{
  Progress out;
  out.status = status();
  out.frozen = frozen_;
  out.snaps_accepted = accepted_;
  out.snaps_rejected = rejected_;
  if (!started_) {
    out.reason = "no valid declared start";
    return out;
  }
  out.stamp_ns = last_ ? last_->stamp_ns : 0;
  out.route_s_m = s_;
  if (const auto edge = path_->edge_offset_of_s(s_)) {
    out.edge = edge->first;
    out.edge_s_m = edge->second;
  }
  const double sigma = sigma_at_travel(travel_);
  out.s_variance_m2 = sigma * sigma;
  out.d_valid = lateral_valid_;
  out.psi_valid = lateral_valid_;
  if (lateral_valid_) {
    out.d_m = d_;
    out.psi_rad = psi_;
  }
  if (correction_) {
    out.correction_stamp_ns = correction_->stamp_ns;
    out.correction_age_s = static_cast<double>(out.stamp_ns - correction_->stamp_ns) * 1e-9;
    out.correction_size_m = correction_->size_m;
    out.correction_landmark_id = correction_->landmark_id;
  }
  switch (out.status) {
    case Status::Acquiring:
      out.reason = last_reason_.empty() ? "waiting for the first landmark" : last_reason_;
      break;
    case Status::DeadReckoning:
      out.reason = format("no accepted snap for %.1f m", travel_ - travel_at_correction_);
      break;
    default:
      out.reason = last_reason_;
  }
  return out;
}

void RouteLocalizer::advance_blend(double distance_m)
{
  if (!target_ || !map_from_odom_) {return;}
  blend_travel_m_ += distance_m;
  const double f = config_.correction_blend_m > 0.0 ?
    std::min(1.0, blend_travel_m_ / config_.correction_blend_m) : 1.0;
  if (f >= 1.0) {
    map_from_odom_ = target_;
    return;
  }
  map_from_odom_ = MapFromOdom{
    blend_from_.x + f * (target_->x - blend_from_.x),
    blend_from_.y + f * (target_->y - blend_from_.y),
    wrap_angle(blend_from_.yaw + f * wrap_angle(target_->yaw - blend_from_.yaw))};
}

void RouteLocalizer::anchor_map_from_odom(double d, double psi)
{
  const auto point = path_->at(s_);
  if (lateral_valid_) {
    d = d_;
    psi = psi_;
  }
  const double x = point.x - std::sin(point.yaw) * d;
  const double y = point.y + std::cos(point.yaw) * d;
  const double yaw = wrap_angle(point.yaw + psi);
  MapFromOdom out;
  out.yaw = wrap_angle(yaw - last_->yaw);
  out.x = x - (std::cos(out.yaw) * last_->x - std::sin(out.yaw) * last_->y);
  out.y = y - (std::sin(out.yaw) * last_->x + std::cos(out.yaw) * last_->y);
  target_ = out;
  // The first value is published as it is; a later one is blended to from the current published
  // value (so a snap during a blend restarts from where the blend is, never stacking).
  if (!map_from_odom_ || config_.correction_blend_m <= 0.0) {
    map_from_odom_ = out;
    blend_from_ = out;
  } else {
    blend_from_ = *map_from_odom_;
  }
  blend_travel_m_ = 0.0;
}

}  // namespace uamc_localization
