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

  std::map<int, std::pair<std::string, std::string>> ends;
  for (const auto & item : snapshot.value("edges").toArray()) {
    const auto edge = item.toObject();
    ends[edge.value("id").toInt()] = {text(edge.value("from")), text(edge.value("to"))};
  }
  std::set<int> ring_edges;
  for (const auto & item : snapshot.value("roundabouts").toArray()) {
    const auto ring = item.toObject();
    // The centre is the mean of the ring's distinct nodes (they lie on a circle).
    std::set<std::string> seen;
    QPointF sum;
    for (const auto & id : ring.value("ring_edges").toArray()) {
      ring_edges.insert(id.toInt());
      const auto edge = ends.find(id.toInt());
      if (edge == ends.end()) {
        continue;
      }
      for (const auto & node : {edge->second.first, edge->second.second}) {
        if (nodes.count(node) && seen.insert(node).second) {
          sum += nodes[node];
        }
      }
    }
    if (!seen.empty()) {
      model.roundabouts.push_back({text(ring.value("id")), sum / static_cast<double>(seen.size())});
    }
  }

  std::map<std::pair<long, long>, std::set<std::string>> groups;
  for (const auto & item : snapshot.value("edges").toArray()) {
    const auto edge = item.toObject();
    const auto from = nodes.find(text(edge.value("from")));
    const auto to = nodes.find(text(edge.value("to")));
    if (from == nodes.end() || to == nodes.end()) {
      continue;
    }
    model.lanes.push_back({from->second, to->second, edge.value("dotted").toBool(),
        ring_edges.count(edge.value("id").toInt()) > 0});
    for (const auto & end : {std::make_pair(text(edge.value("from")), from->second),
        std::make_pair(text(edge.value("to")), to->second)})
    {
      groups[{std::lround(end.second.x() * 1000.0), std::lround(end.second.y() * 1000.0)}]
        .insert(end.first);
    }
  }
  // Co-located nodes (three or more) are a junction's centre.
  for (const auto & group : groups) {
    if (group.second.size() >= 3) {
      model.junctions.emplace_back(group.first.first / 1000.0, group.first.second / 1000.0);
    }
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
    model.route.yaw.push_back(point.at(2).toDouble());
    model.route.s.push_back(point.at(3).toDouble());
  }

  if (model.lanes.empty()) {
    return std::nullopt;
  }
  const auto bounds = index.value("bounds").toArray();
  if (bounds.size() == 4) {
    model.bounds = QRectF(QPointF(bounds.at(0).toDouble(), bounds.at(1).toDouble()),
        QPointF(bounds.at(2).toDouble(), bounds.at(3).toDouble())).normalized();
  } else {
    QPointF low = model.lanes.front().from;
    QPointF high = low;
    for (const auto & lane : model.lanes) {
      for (const auto & p : {lane.from, lane.to}) {
        low = QPointF(std::min(low.x(), p.x()), std::min(low.y(), p.y()));
        high = QPointF(std::max(high.x(), p.x()), std::max(high.y(), p.y()));
      }
    }
    model.bounds = QRectF(low, high).adjusted(-1.0, -1.0, 1.0, 1.0);
  }
  return model;
}

std::optional<Pose2d> CourseModel::pose_on_route(
  double route_s_m, std::optional<double> d_m, std::optional<double> psi_rad) const
{
  if (route.s.empty() || !std::isfinite(route_s_m)) {
    return std::nullopt;
  }
  const double s = std::clamp(route_s_m, route.s.front(), route.s.back());
  const auto upper = std::lower_bound(route.s.begin(), route.s.end(), s);
  const std::size_t hi = std::min<std::size_t>(upper - route.s.begin(), route.s.size() - 1);
  const std::size_t lo = hi > 0 && route.s[hi] > s ? hi - 1 : hi;
  const double span = route.s[hi] - route.s[lo];
  const double t = span > 1e-9 ? (s - route.s[lo]) / span : 0.0;
  const QPointF p = route.points[lo] + (route.points[hi] - route.points[lo]) * t;
  // The tangent changes slowly between samples, so the nearer sample's heading is close enough.
  const double yaw = route.yaw[t < 0.5 ? lo : hi];
  Pose2d pose{p.x(), p.y(), yaw};
  if (d_m && std::isfinite(*d_m)) {
    pose.x += -std::sin(yaw) * *d_m;
    pose.y += std::cos(yaw) * *d_m;
  }
  if (psi_rad && std::isfinite(*psi_rad)) {
    pose.yaw += *psi_rad;
  }
  return pose;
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
