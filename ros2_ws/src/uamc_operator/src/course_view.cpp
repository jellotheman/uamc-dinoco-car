#include "course_view.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include <QJsonArray>
#include <QPainter>
#include <QPainterPath>

namespace uamc
{
namespace
{
constexpr double PI = 3.14159265358979323846;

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

CourseView::CourseView(const QJsonObject & settings, QWidget * parent) : QWidget(parent)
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

void CourseView::paintEvent(QPaintEvent *)
{
  QPainter painter(this);
  painter.setRenderHint(QPainter::Antialiasing);
  painter.fillRect(rect(), QColor("#e9edf0"));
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
