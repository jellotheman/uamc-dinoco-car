#include "course_view.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <QJsonArray>
#include <QPainter>
#include <QPainterPath>
#include <QTransform>

namespace uamc
{
namespace
{
constexpr double PI = 3.14159265358979323846;
// uamc_interfaces/SignalState values; the view only needs the colours.
constexpr uint8_t SIGNAL_RED = 1;
constexpr uint8_t SIGNAL_YELLOW = 2;
constexpr uint8_t SIGNAL_GREEN = 3;

QColor lamp_colour(uint8_t state)
{
  switch (state) {
    case SIGNAL_RED: return QColor("#d93636");
    case SIGNAL_YELLOW: return QColor("#f2b01e");
    case SIGNAL_GREEN: return QColor("#2fa84f");
    default: return QColor("#8a949b");
  }
}

Pose2d pose(const QJsonArray & values)
{
  return {values.at(0).toDouble(), values.at(1).toDouble(), values.at(2).toDouble()};
}

QPointF transform(const Pose2d & at, double x, double y)
{
  return QPointF(
    at.x + x * std::cos(at.yaw) - y * std::sin(at.yaw),
    at.y + x * std::sin(at.yaw) + y * std::cos(at.yaw));
}

QPainterPath polyline(const std::vector<QPointF> & points)
{
  QPainterPath path;
  if (!points.empty()) {
    path.moveTo(points.front());
    for (const auto & sample : points) {
      path.lineTo(sample);
    }
  }
  return path;
}
}  // namespace

CourseView::CourseView(
  const QJsonObject & settings, std::optional<CourseModel> course, QWidget * parent)
: QWidget(parent), course_(std::move(course))
{
  setMinimumSize(520, 360);
  const auto scene = settings.value("scene").toObject();
  const auto profile = settings.value("profile").toObject();
  lane_width_ = scene.value("clear_lane_width_m").toDouble(0.35);
  paint_width_ = scene.value("paint_width_m").toDouble(0.02);
  front_ = profile.value("footprint_front").toDouble(0.30);
  rear_ = profile.value("footprint_rear").toDouble(0.10);
  half_width_ = profile.value("footprint_half_width").toDouble(0.125);
  // A physical session keeps the car's profile, with the outline as distances to each side.
  const auto outline = profile.value("footprint").toObject();
  if (!outline.isEmpty()) {
    front_ = outline.value("front").toDouble(front_);
    rear_ = outline.value("rear").toDouble(rear_);
    half_width_ = std::max(outline.value("left").toDouble(half_width_),
                           outline.value("right").toDouble(half_width_));
  }
  for (const auto & item : scene.value("segments").toArray()) {
    const auto segment = item.toObject();
    const auto start = pose(segment.value("start").toArray());
    const double length = segment.value("length_m").toDouble();
    const double curvature = length > 0.0 ? segment.value("turn_rad").toDouble() / length : 0.0;
    const int steps = std::max(1, static_cast<int>(std::ceil(length / 0.025)));
    for (int i = 0; i <= steps; ++i) {
      const double distance = i * length / steps;
      const double turn = distance * curvature;
      const auto p = std::abs(curvature) < 1e-9 ? transform(start, distance, 0.0) :
        transform(start, std::sin(turn) / curvature, (1.0 - std::cos(turn)) / curvature);
      const Pose2d sample{p.x(), p.y(), start.yaw + turn};
      center_.push_back(p);
      left_.push_back(transform(sample, 0.0, (lane_width_ + paint_width_) / 2.0));
      right_.push_back(transform(sample, 0.0, -(lane_width_ + paint_width_) / 2.0));
    }
  }
  const auto fixture = scene.value("obstacles").toObject().value(
    settings.value("obstacle").toString()).toObject();
  if (!fixture.isEmpty()) {
    obstacle_ = pose(fixture.value("pose").toArray());
    const auto size = fixture.value("size_m").toArray();
    obstacle_length_ = size.at(0).toDouble();
    obstacle_width_ = size.at(1).toDouble();
  }
}

void CourseView::set_follow(bool enabled)
{
  follow_ = enabled;
  update();
}

void CourseView::update_observations(
  std::optional<Pose2d> car, std::vector<QPointF> lane, std::vector<QPointF> scan)
{
  car_ = car;
  lane_ = std::move(lane);
  scan_ = std::move(scan);
  update();
}

void CourseView::update_course_state(
  std::optional<Pose2d> map_car, std::map<std::string, uint8_t> signal_states)
{
  map_car_ = map_car;
  signal_states_ = std::move(signal_states);
  update();
}

void CourseView::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), QColor("#e9edf0"));
  if (course_) {
    paint_course(painter);
    return;
  }
  if (center_.empty()) {
    painter.setPen(QColor("#243640"));
    painter.drawText(rect(), Qt::AlignCenter, "Practice geometry unavailable");
    return;
  }
  auto bounds = polyline(center_).boundingRect().adjusted(-0.4, -0.4, 0.4, 0.4);
  if (follow_ && car_) {
    bounds = QRectF(car_->x - 1.25, car_->y - 0.9, 2.5, 1.8);
  }
  const double scale = std::min((width() - 24.0) / bounds.width(), (height() - 48.0) / bounds.height());
  painter.save();
  painter.translate(width() / 2.0, height() / 2.0 + 8.0);
  painter.scale(scale, -scale);
  painter.translate(-bounds.center());
  painter.setPen(QPen(QColor("#36414a"), lane_width_ + 0.11, Qt::SolidLine, Qt::FlatCap));
  painter.drawPath(polyline(center_));
  painter.setPen(QPen(QColor("#f5f4ec"), paint_width_, Qt::SolidLine, Qt::FlatCap));
  painter.drawPath(polyline(left_));
  painter.drawPath(polyline(right_));
  if (obstacle_) {
    painter.save();
    painter.translate(obstacle_->x, obstacle_->y);
    painter.rotate(obstacle_->yaw * 180.0 / PI);
    painter.setPen(QPen(QColor("#a12933"), 0.012, Qt::DashLine));
    painter.setBrush(QColor("#f29996"));
    painter.drawRect(QRectF(-obstacle_length_ / 2, -obstacle_width_ / 2,
        obstacle_length_, obstacle_width_));
    painter.restore();
  }
  if (car_) {
    painter.save();
    painter.translate(car_->x, car_->y);
    painter.rotate(car_->yaw * 180.0 / PI);
    painter.setPen(QPen(QColor("#f07d30"), 0.016, Qt::SolidLine, Qt::RoundCap));
    for (const auto & hit : scan_) {
      painter.drawPoint(hit);
    }
    painter.setPen(QPen(QColor("#00c8b0"), 0.020, Qt::SolidLine, Qt::RoundCap));
    painter.drawPath(polyline(lane_));
    painter.setPen(QPen(QColor("#175378"), 0.016));
    painter.setBrush(QColor("#65b5e6"));
    painter.drawRect(QRectF(-rear_, -half_width_, front_ + rear_, 2 * half_width_));
    painter.drawLine(QPointF(0.0, 0.0), QPointF(front_ + 0.07, 0.0));
    painter.drawLine(QPointF(front_ + 0.07, 0.0), QPointF(front_ + 0.02, 0.045));
    painter.drawLine(QPointF(front_ + 0.07, 0.0), QPointF(front_ + 0.02, -0.045));
    painter.restore();
  }
  painter.restore();
  painter.setPen(QColor("#243640"));
  painter.drawText(12, 22, car_ ? "Simulator world pose   ·   Planned obstacle placement" :
    "Simulator world pose unknown   ·   Planned obstacle placement");
}
}  // namespace uamc

namespace uamc
{
void CourseView::paint_course(QPainter & painter)
{
  const auto & course = *course_;
  const auto & truth = car_;
  // Carry the same footprint the old scene uses; follow mode keeps whichever car is known.
  QRectF bounds = course.bounds;
  const auto followed = truth ? truth : map_car_;
  if (follow_ && followed) {
    bounds = QRectF(followed->x - 1.25, followed->y - 0.9, 2.5, 1.8);
  }
  const double scale = std::min((width() - 24.0) / bounds.width(), (height() - 48.0) / bounds.height());
  painter.save();
  painter.translate(width() / 2.0, height() / 2.0 + 8.0);
  painter.scale(scale, -scale);
  painter.translate(-bounds.center());
  const QTransform world = painter.transform();
  const double road = course.lane_width_m + 0.11;

  // Road: one stroke per lane, the roundabout ring tinted so it reads as one thing.
  for (const bool ring : {false, true}) {
    painter.setPen(QPen(QColor(ring ? "#3b4a57" : "#36414a"), road, Qt::SolidLine, Qt::RoundCap));
    for (const auto & lane : course.lanes) {
      if (lane.ring == ring) {
        painter.drawLine(lane.from, lane.to);
      }
    }
  }
  // Lane paint: both edges of every lane, dashed on an edge that may be passed over.
  for (const auto & lane : course.lanes) {
    const QPointF delta = lane.to - lane.from;
    const double length = std::hypot(delta.x(), delta.y());
    if (length < 1e-6) {
      continue;
    }
    const QPointF normal(-delta.y() / length, delta.x() / length);
    const double offset = (course.lane_width_m + 0.02) / 2.0;
    for (const double side : {1.0, -1.0}) {
      const bool centre = lane.dotted && side == (course.traffic_side == "keep_left" ? -1.0 : 1.0);
      painter.setPen(QPen(QColor("#f5f4ec"), 0.02, centre ? Qt::DashLine : Qt::SolidLine,
          Qt::FlatCap));
      painter.drawLine(lane.from + normal * (side * offset), lane.to + normal * (side * offset));
    }
  }
  // The planned route, over the road and under everything standing on it.
  if (!course.route.points.empty()) {
    painter.setPen(QPen(QColor(242, 177, 52, 150), 0.10, Qt::SolidLine, Qt::RoundCap, Qt::RoundJoin));
    painter.drawPath(polyline(course.route.points));
  }
  for (const auto & crosswalk : course.crosswalks) {
    painter.save();
    painter.translate(crosswalk.at.x, crosswalk.at.y);
    painter.rotate(crosswalk.at.yaw * 180.0 / PI);
    painter.setPen(Qt::NoPen);
    painter.setBrush(QColor("#f5f4ec"));
    const int stripes = 9;
    const double step = crosswalk.width_m / stripes;
    for (int i = 0; i < stripes; i += 2) {
      painter.drawRect(QRectF(-crosswalk.length_m / 2.0, -crosswalk.width_m / 2.0 + i * step,
          crosswalk.length_m, step));
    }
    painter.restore();
  }
  for (const auto & bay : course.bays) {
    painter.save();
    painter.translate(bay.at.x, bay.at.y);
    painter.rotate(bay.at.yaw * 180.0 / PI);
    painter.setPen(QPen(QColor("#f5f4ec"), 0.02));
    painter.setBrush(QColor(101, 181, 230, 70));
    painter.drawRect(QRectF(-bay.length_m / 2.0, -bay.width_m / 2.0, bay.length_m, bay.width_m));
    painter.restore();
  }
  for (const auto & line : course.stop_lines) {
    painter.save();
    painter.translate(line.at.x, line.at.y);
    painter.rotate(line.at.yaw * 180.0 / PI);
    QColor colour("#f5f4ec");
    if (!line.signal_id.empty()) {
      const auto state = signal_states_.find(line.signal_id);
      colour = lamp_colour(state == signal_states_.end() ? 0 : state->second);
    }
    painter.setPen(QPen(colour, 0.04, line.yield ? Qt::DashLine : Qt::SolidLine, Qt::FlatCap));
    const double half = course.lane_width_m / 2.0;
    painter.drawLine(QPointF(0.0, -half), QPointF(0.0, half));
    painter.restore();
  }
  for (const auto & signal : course.heads) {
    const auto state = signal_states_.find(signal.id);
    painter.setPen(QPen(QColor("#1c242a"), 0.012));
    painter.setBrush(lamp_colour(state == signal_states_.end() ? 0 : state->second));
    painter.drawEllipse(QPointF(signal.at.x, signal.at.y), 0.05, 0.05);
  }
  painter.setPen(QPen(QColor("#1c242a"), 0.01));
  painter.setBrush(QColor("#fff3b0"));
  for (const auto & sign : course.signs) {
    painter.drawRect(QRectF(sign.at.x - 0.035, sign.at.y - 0.035, 0.07, 0.07));
  }

  auto draw_car = [&](const Pose2d & at, bool estimate) {
      painter.save();
      painter.translate(at.x, at.y);
      painter.rotate(at.yaw * 180.0 / PI);
      if (estimate) {
        painter.setPen(QPen(QColor("#b0289a"), 0.02, Qt::DashLine));
        painter.setBrush(Qt::NoBrush);
      } else {
        painter.setPen(QPen(QColor("#175378"), 0.016));
        painter.setBrush(QColor("#65b5e6"));
      }
      painter.drawRect(QRectF(-rear_, -half_width_, front_ + rear_, 2 * half_width_));
      painter.drawLine(QPointF(0.0, 0.0), QPointF(front_ + 0.07, 0.0));
      painter.drawLine(QPointF(front_ + 0.07, 0.0), QPointF(front_ + 0.02, 0.045));
      painter.drawLine(QPointF(front_ + 0.07, 0.0), QPointF(front_ + 0.02, -0.045));
      painter.restore();
    };
  if (truth) {
    painter.save();
    painter.translate(truth->x, truth->y);
    painter.rotate(truth->yaw * 180.0 / PI);
    painter.setPen(QPen(QColor("#f07d30"), 0.016, Qt::SolidLine, Qt::RoundCap));
    for (const auto & hit : scan_) {
      painter.drawPoint(hit);
    }
    painter.setPen(QPen(QColor("#00c8b0"), 0.020, Qt::SolidLine, Qt::RoundCap));
    painter.drawPath(polyline(lane_));
    painter.restore();
    draw_car(*truth, false);
  }
  if (map_car_) {
    draw_car(*map_car_, true);
  }
  painter.restore();

  // Names go on after the world transform is undone, so they stay readable at any scale.
  QFont font = painter.font();
  font.setPointSizeF(7.5);
  painter.setFont(font);
  painter.setPen(QColor("#243640"));
  auto label = [&](const QPointF & at, const std::string & name) {
      painter.drawText(world.map(at) + QPointF(4.0, -4.0), QString::fromStdString(name));
    };
  for (const auto & bay : course.bays) {label({bay.at.x, bay.at.y}, bay.id);}
  for (const auto & sign : course.signs) {label({sign.at.x, sign.at.y}, sign.type);}
  for (const auto & signal : course.heads) {label({signal.at.x, signal.at.y}, signal.id);}
  for (const auto & ring : course.roundabouts) {
    painter.drawText(world.map(ring.centre) - QPointF(8.0, -3.0), "ring");
  }
  font.setPointSizeF(font.pointSizeF() + 1.0);
  painter.setFont(font);
  painter.setPen(QColor("#175378"));
  painter.drawText(12, 22, truth ? "Sim world pose (blue)" : "Sim world pose unknown");
  painter.setPen(QColor("#b0289a"));
  painter.drawText(width() / 2 - 40, 22, map_car_ ? "Map pose (dashed)" : "Map pose: none");
  painter.setPen(QColor("#b07a10"));
  painter.drawText(width() - 110, 22, course.route.points.empty() ? "No route" : "Route (amber)");
}
}  // namespace uamc
