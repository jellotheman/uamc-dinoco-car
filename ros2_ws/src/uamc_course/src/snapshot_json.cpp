#include "uamc_course/snapshot_json.hpp"

#include <cmath>
#include <cstdio>
#include <sstream>
#include <vector>

#include "uamc_course/reference.hpp"

namespace uamc_course
{
namespace
{

class Json
{
public:
  std::string str() const {return out_.str();}

  Json & open(char bracket)
  {
    separate();
    out_ << bracket;
    fresh_ = true;
    return *this;
  }
  Json & close(char bracket)
  {
    out_ << bracket;
    fresh_ = false;
    return *this;
  }
  Json & key(const std::string & name)
  {
    separate();
    text(name);
    out_ << ':';
    fresh_ = true;
    return *this;
  }
  Json & value(const std::string & v) {separate(); text(v); return *this;}
  Json & value(const char * v) {return value(std::string(v));}
  Json & value(bool v) {separate(); out_ << (v ? "true" : "false"); return *this;}
  Json & value(double v)
  {
    separate();
    if (!std::isfinite(v)) {
      out_ << "null";
    } else {
      char buffer[40];
      std::snprintf(buffer, sizeof buffer, "%.17g", v);
      out_ << buffer;
    }
    return *this;
  }
  Json & value(int v) {separate(); out_ << v; return *this;}

  template<typename T>
  Json & field(const std::string & name, const T & v) {return key(name).value(v);}

private:
  void separate()
  {
    if (!fresh_) {out_ << ',';}
    fresh_ = false;
  }
  void text(const std::string & s)
  {
    out_ << '"';
    for (unsigned char c : s) {
      switch (c) {
        case '"': out_ << "\\\""; break;
        case '\\': out_ << "\\\\"; break;
        case '\n': out_ << "\\n"; break;
        case '\r': out_ << "\\r"; break;
        case '\t': out_ << "\\t"; break;
        default:
          if (c < 0x20) {
            char buffer[8];
            std::snprintf(buffer, sizeof buffer, "\\u%04x", c);
            out_ << buffer;
          } else {
            out_ << static_cast<char>(c);
          }
      }
    }
    out_ << '"';
  }

  std::ostringstream out_;
  bool fresh_ = true;
};

template<typename T, typename Fn>
void list(Json & j, const std::string & name, const std::vector<T> & items, Fn write)
{
  j.key(name).open('[');
  for (const auto & item : items) {
    j.open('{');
    write(item);
    j.close('}');
  }
  j.close(']');
}

void edge_ids(Json & j, const std::string & name, const std::vector<EdgeId> & ids)
{
  j.key(name).open('[');
  for (EdgeId id : ids) {j.value(static_cast<int>(id));}
  j.close(']');
}

}  // namespace

std::string snapshot_to_json(const CourseSnapshot & course)
{
  Json j;
  const Overlay & o = course.overlay();
  j.open('{');
  j.field("schema", "uamc.course_snapshot/1");
  j.field("course_id", course.course_id());
  j.field("revision", course.revision());
  j.field("traffic_side", to_string(course.traffic_side()));
  j.field("graph_sha256", course.graph_sha256());
  j.field("overlay_sha256", course.overlay_sha256());

  list(j, "nodes", course.nodes(), [&](const Node & n) {
      j.field("id", n.id).field("x", n.x).field("y", n.y);
    });
  list(j, "edges", course.edges(), [&](const Edge & e) {
      j.field("id", static_cast<int>(e.id)).field("from", e.from).field("to", e.to)
      .field("dotted", e.dotted).field("length_m", e.length_m).field("reversed", e.reversed);
    });
  list(j, "starts", course.starts(), [&](const StartPose & s) {
      j.field("id", s.id).field("node", s.node).field("x", s.x).field("y", s.y)
      .field("yaw_rad", s.yaw_rad);
    });
  list(j, "junctions", course.junctions(), [&](const Junction & junction) {
      j.field("x", junction.x).field("y", junction.y);
      j.key("nodes").open('[');
      for (const auto & node : junction.nodes) {j.value(node);}
      j.close(']');
    });
  list(j, "landmarks", course.landmarks(), [&](const Landmark & l) {
      j.field("id", l.id).field("kind", to_string(l.kind)).field("edge", static_cast<int>(l.edge))
      .field("offset_m", l.offset_m).field("x", l.x).field("y", l.y).field("yaw_rad", l.yaw_rad);
    });
  list(j, "stop_lines", o.stop_lines, [&](const StopLine & s) {
      j.field("id", s.id).field("edge", static_cast<int>(s.edge))
      .field("offset_m", s.offset_m).field("kind", s.kind).field("zone", s.zone);
    });
  list(j, "signals", o.signals, [&](const Signal & s) {
      j.field("id", s.id).field("stop_line", s.stop_line);
      list(j, "movements", s.movements, [&](const SignalMovement & m) {
          j.field("id", m.id).field("from_edge", static_cast<int>(m.from_edge))
          .field("to_edge", static_cast<int>(m.to_edge));
        });
    });
  list(j, "crosswalks", o.crosswalks, [&](const Crosswalk & c) {
      j.field("id", c.id).field("edge", static_cast<int>(c.edge))
      .field("offset_m", c.offset_m).field("length_m", c.length_m).field("zone", c.zone);
    });
  list(j, "finish_lines", o.finish_lines, [&](const FinishLine & f) {
      j.field("id", f.id).field("edge", static_cast<int>(f.edge)).field("offset_m", f.offset_m);
    });
  list(j, "signs", o.signs, [&](const Sign & s) {
      j.field("id", s.id).field("type", s.type).field("edge", static_cast<int>(s.edge))
      .field("offset_m", s.offset_m).field("stop_line", s.stop_line);
    });
  list(j, "parking_bays", o.parking_bays, [&](const ParkingBay & b) {
      j.field("id", b.id).field("edge", static_cast<int>(b.edge)).field("side", b.side)
      .field("x", b.x).field("y", b.y).field("yaw_rad", b.yaw_rad)
      .field("length_m", b.length_m).field("width_m", b.width_m).field("entry", b.entry);
    });
  list(j, "roundabouts", o.roundabouts, [&](const Roundabout & r) {
      j.field("id", r.id).field("ring_zone", r.ring_zone);
      for (const auto & circle : course.roundabout_geometry()) {
        if (circle.id == r.id) {
          j.field("centre_x", circle.x).field("centre_y", circle.y).field("radius_m", circle.radius_m);
        }
      }
      edge_ids(j, "ring_edges", r.ring_edges);
      list(j, "entries", r.entries, [&](const RoundaboutPort & p) {
          j.field("id", p.id).field("edge", static_cast<int>(p.edge));
          if (!p.zone.empty()) {j.field("zone", p.zone);}
        });
      list(j, "exits", r.exits, [&](const RoundaboutPort & p) {
          j.field("id", p.id).field("edge", static_cast<int>(p.edge));
        });
    });
  list(j, "zones", o.zones, [&](const Zone & z) {
      j.field("id", z.id).field("kind", z.kind);
      j.key("polygon").open('[');
      for (const Point2 & p : z.polygon) {
        j.open('[').value(p.x).value(p.y).close(']');
      }
      j.close(']');
      edge_ids(j, "edges", z.edges);
      list(j, "rules", z.rules, [&](const ZoneRule & r) {
          j.field("type", r.type);
          j.key("params").open('{');
          for (const auto & kv : r.params) {j.field(kv.first, kv.second);}
          j.close('}');
        });
    });
  // The one speed encoding: zone `speed_limit` rules resolved to edges (lowest where they overlap).
  const std::vector<std::pair<EdgeId, double>> limits(
    course.speed_limits().begin(), course.speed_limits().end());
  list(j, "speed_limits", limits, [&](const std::pair<EdgeId, double> & limit) {
      j.field("edge", limit.first).field("speed_mps", limit.second);
    });
  list(j, "closures", o.closures, [&](const Closure & c) {
      j.field("id", c.id).field("active", c.active).field("reason", c.reason);
      edge_ids(j, "edges", c.edges);
    });
  j.close('}');
  return j.str() + "\n";
}

std::string snapshot_to_json(
  const CourseSnapshot & course, const PlannedRoute & route, const ReferenceConfig & config,
  double spacing_m)
{
  std::vector<EdgeId> edges;
  const auto path = plan_route_reference(course, route.start_id, route.via, route.to, config, &edges);
  Json j;
  j.open('{');
  j.field("start", route.start_id);
  j.key("via").open('[');
  for (const auto & node : route.via) {j.value(node);}
  j.close(']');
  j.field("to", route.to).field("length_m", path->length());
  edge_ids(j, "edges", edges);
  j.key("path").open('[');
  double next = 0.0;
  const auto & points = path->points();
  for (std::size_t i = 0; i < points.size(); ++i) {
    const auto & p = points[i];
    if (i != 0 && i + 1 != points.size() && p.s < next) {continue;}
    next = p.s + spacing_m;
    j.open('[').value(p.x).value(p.y).value(p.yaw).value(p.s).close(']');
  }
  j.close(']');
  // Where each landmark on the route is along it, every pass: one mapping for all consumers.
  j.key("landmarks").open('[');
  for (const auto & landmark : course.landmarks()) {
    const auto passes = path->s_of_edge_offset(landmark.edge, landmark.offset_m);
    if (passes.empty()) {continue;}
    j.open('{').field("id", landmark.id);
    j.key("s").open('[');
    for (const double s : passes) {j.value(s);}
    j.close(']').close('}');
  }
  j.close(']');
  j.close('}');
  std::string document = snapshot_to_json(course);
  const auto end = document.rfind('}');
  document.resize(end);
  return document + ",\"planned_route\":" + j.str() + "}\n";
}

}  // namespace uamc_course
