#include "course_model.hpp"

#include <algorithm>
#include <cmath>
#include <map>
#include <set>
#include <utility>

#include <QDir>
#include <QFile>
#include <QFileInfo>
#include <QJsonArray>
#include <QJsonDocument>

namespace uamc
{
namespace
{
Pose2d pose_of(const QJsonObject & item, const char * yaw_key = "yaw")
{
  return {item.value("x").toDouble(), item.value("y").toDouble(), item.value(yaw_key).toDouble()};
}

std::string text(const QJsonValue & value) {return value.toString().toStdString();}

// The bounds a course is drawn in when its index names none: the lanes, a metre round.
QRectF bounds_of(const std::vector<CourseLane> & lanes)
{
  QPointF low = lanes.front().from;
  QPointF high = low;
  for (const auto & lane : lanes) {
    for (const auto & p : {lane.from, lane.to}) {
      low = QPointF(std::min(low.x(), p.x()), std::min(low.y(), p.y()));
      high = QPointF(std::max(high.x(), p.x()), std::max(high.y(), p.y()));
    }
  }
  return QRectF(low, high).adjusted(-1.0, -1.0, 1.0, 1.0);
}
}  // namespace

std::optional<CourseModel> parse_course_view(const QJsonObject & document)
{
  if (document.value("schema").toString() != "uamc.course_view/1") {
    return std::nullopt;
  }
  const auto snapshot = document.value("snapshot").toObject();
  const auto index = document.value("index").toObject();
  std::map<std::string, QPointF> nodes;
  for (const auto & item : snapshot.value("nodes").toArray()) {
    const auto node = item.toObject();
    nodes[text(node.value("id"))] = QPointF(node.value("x").toDouble(), node.value("y").toDouble());
  }
  CourseModel model;
  model.course_id = text(document.value("course_id"));
  model.revision = text(document.value("revision"));
  model.traffic_side = text(snapshot.value("traffic_side"));

  // The ring's circle and the junctions are the course library's: the snapshot carries them.
  std::set<int> ring_edges;
  for (const auto & item : snapshot.value("roundabouts").toArray()) {
    const auto ring = item.toObject();
    for (const auto & id : ring.value("ring_edges").toArray()) {
      ring_edges.insert(id.toInt());
    }
    model.roundabouts.push_back({text(ring.value("id")),
        QPointF(ring.value("centre_x").toDouble(), ring.value("centre_y").toDouble())});
  }
  for (const auto & item : snapshot.value("junctions").toArray()) {
    const auto junction = item.toObject();
    model.junctions.emplace_back(junction.value("x").toDouble(), junction.value("y").toDouble());
  }
  for (const auto & item : snapshot.value("edges").toArray()) {
    const auto edge = item.toObject();
    const auto from = nodes.find(text(edge.value("from")));
    const auto to = nodes.find(text(edge.value("to")));
    if (from == nodes.end() || to == nodes.end()) {
      continue;
    }
    model.lanes.push_back({from->second, to->second, edge.value("dotted").toBool(),
        ring_edges.count(edge.value("id").toInt()) > 0});
  }

  std::map<std::string, std::string> signal_of_line;
  for (const auto & item : snapshot.value("signals").toArray()) {
    const auto signal = item.toObject();
    signal_of_line[text(signal.value("stop_line"))] = text(signal.value("id"));
  }
  const auto stop_lines = index.value("stop_lines").toObject();
  for (auto it = stop_lines.begin(); it != stop_lines.end(); ++it) {
    const auto line = it.value().toObject();
    const auto id = it.key().toStdString();
    model.stop_lines.push_back({id, pose_of(line), line.value("kind").toString() == "yield",
        signal_of_line.count(id) ? signal_of_line[id] : std::string{}});
  }
  const auto crosswalks = index.value("crosswalks").toObject();
  for (auto it = crosswalks.begin(); it != crosswalks.end(); ++it) {
    const auto item = it.value().toObject();
    model.crosswalks.push_back({it.key().toStdString(), pose_of(item),
        item.value("length_m").toDouble(), item.value("width_m").toDouble()});
  }
  const auto signs = index.value("signs").toObject();
  for (auto it = signs.begin(); it != signs.end(); ++it) {
    const auto item = it.value().toObject();
    model.signs.push_back({it.key().toStdString(), text(item.value("type")), pose_of(item)});
  }
  const auto bays = index.value("parking_bays").toObject();
  for (auto it = bays.begin(); it != bays.end(); ++it) {
    const auto item = it.value().toObject();
    model.bays.push_back({it.key().toStdString(), pose_of(item),
        item.value("length_m").toDouble(), item.value("width_m").toDouble()});
  }
  const auto finish_lines = index.value("finish_lines").toObject();
  for (auto it = finish_lines.begin(); it != finish_lines.end(); ++it) {
    model.finish_lines.push_back({it.key().toStdString(), pose_of(it.value().toObject())});
  }
  // The lane's width is the course manifest's lane paint, when the document carries one.
  const auto paint = document.value("scene_manifest").toObject().value("lane_paint").toObject();
  if (paint.contains("clear_lane_width_m")) {
    model.lane_width_m = paint.value("clear_lane_width_m").toDouble();
  }
  const auto head_items = index.value("signals").toObject();
  for (auto it = head_items.begin(); it != head_items.end(); ++it) {
    const auto item = it.value().toObject();
    CourseSignal signal{it.key().toStdString(), pose_of(item), text(item.value("stop_line")), {}};
    for (const auto & movement : item.value("movements").toArray()) {
      signal.movements.push_back(movement.toString().toStdString());
    }
    model.heads.push_back(signal);
  }

  const auto route = snapshot.value("planned_route").toObject();
  model.route.start = text(route.value("start"));
  model.route.to = text(route.value("to"));
  model.route.length_m = route.value("length_m").toDouble();
  for (const auto & id : route.value("edges").toArray()) {
    model.route.edges.push_back(id.toInt());
  }
  for (const auto & item : route.value("path").toArray()) {
    const auto point = item.toArray();
    if (point.size() < 4) {
      continue;
    }
    model.route.points.emplace_back(point.at(0).toDouble(), point.at(1).toDouble());
  }

  if (model.lanes.empty()) {
    return std::nullopt;
  }
  const auto bounds = index.value("bounds").toArray();
  if (bounds.size() == 4) {
    model.bounds = QRectF(QPointF(bounds.at(0).toDouble(), bounds.at(1).toDouble()),
        QPointF(bounds.at(2).toDouble(), bounds.at(3).toDouble())).normalized();
  } else {
    model.bounds = bounds_of(model.lanes);
  }
  return model;
}

std::optional<CourseModel> legacy_course_model(const QJsonObject & scene)
{
  CourseModel model;
  model.course_id = "archived scene";
  model.lane_width_m = scene.value("clear_lane_width_m").toDouble(model.lane_width_m);
  for (const auto & item : scene.value("segments").toArray()) {
    const auto segment = item.toObject();
    const auto start = segment.value("start").toArray();
    const double length = segment.value("length_m").toDouble();
    const double yaw = start.at(2).toDouble();
    const double curvature = length > 0.0 ? segment.value("turn_rad").toDouble() / length : 0.0;
    const int steps = std::abs(curvature) < 1e-9 ? 1 : std::max(1, static_cast<int>(std::ceil(length / 0.025)));
    QPointF previous;
    for (int i = 0; i <= steps; ++i) {
      const double distance = i * length / steps;
      const double turn = distance * curvature;
      const double along = std::abs(curvature) < 1e-9 ? distance : std::sin(turn) / curvature;
      const double across = std::abs(curvature) < 1e-9 ? 0.0 : (1.0 - std::cos(turn)) / curvature;
      const QPointF point(
        start.at(0).toDouble() + along * std::cos(yaw) - across * std::sin(yaw),
        start.at(1).toDouble() + along * std::sin(yaw) + across * std::cos(yaw));
      if (i > 0) {
        model.lanes.push_back({previous, point, false, false});
      }
      previous = point;
    }
  }
  if (model.lanes.empty()) {
    return std::nullopt;
  }
  model.bounds = bounds_of(model.lanes);
  return model;
}

std::optional<CourseModel> load_course_view(
  const QJsonObject & session, const std::string & session_file)
{
  const auto name = session.value("course_view").toString();
  if (name.isEmpty()) {
    return std::nullopt;
  }
  const QFileInfo base(QString::fromStdString(session_file));
  QFile file(QDir(base.absolutePath()).filePath(name));
  if (!file.open(QIODevice::ReadOnly)) {
    return std::nullopt;
  }
  return parse_course_view(QJsonDocument::fromJson(file.readAll()).object());
}
}  // namespace uamc
