#include <yaml-cpp/yaml.h>

#include <cmath>
#include <fstream>
#include <initializer_list>
#include <map>
#include <set>
#include <sstream>

#include "uamc_course/error.hpp"
#include "uamc_course/overlay.hpp"
#include "uamc_course/sha256.hpp"

namespace uamc_course
{

const char * to_string(TrafficSide side)
{
  return side == TrafficSide::KeepLeft ? "keep_left" : "keep_right";
}

const char * to_string(StopRule rule)
{
  switch (rule) {
    case StopRule::Stop: return "stop";
    case StopRule::Yield: return "yield";
    case StopRule::Signal: return "signal";
  }
  return "";
}

std::optional<StopRule> parse_stop_rule(const std::string & kind)
{
  for (const auto rule : {StopRule::Stop, StopRule::Yield, StopRule::Signal}) {
    if (kind == to_string(rule)) {return rule;}
  }
  return std::nullopt;
}

namespace
{

/// Reads typed fields and records every problem with its path instead of
/// stopping at the first.
class Reader
{
public:
  Reader(std::string label, std::vector<Issue> & issues)
  : label_(std::move(label)), issues_(issues) {}

  void problem(const std::string & code, const std::string & path, const std::string & message)
  {
    issues_.push_back({code, label_ + ": " + path + ": " + message});
  }

  /// Item must be a map containing only `allowed` keys.
  bool map_with_keys(
    const YAML::Node & node, const std::string & path, std::initializer_list<const char *> allowed)
  {
    if (!node.IsMap()) {
      problem("overlay.structure", path, "expected a mapping");
      return false;
    }
    for (const auto & entry : node) {
      const std::string key = entry.first.as<std::string>("");
      bool known = false;
      for (const char * name : allowed) {known = known || key == name;}
      if (!known) {problem("overlay.structure", path, "unknown key '" + key + "'");}
    }
    return true;
  }

  template<typename T>
  bool required(const YAML::Node & node, const char * key, const std::string & path, T & out)
  {
    if (!node[key]) {
      problem("overlay.structure", path, std::string("missing '") + key + "'");
      return false;
    }
    return convert(node[key], key, path, out);
  }

  template<typename T>
  bool optional(const YAML::Node & node, const char * key, const std::string & path, T & out)
  {
    return node[key] ? convert(node[key], key, path, out) : true;
  }

  template<typename T>
  bool required_list(
    const YAML::Node & node, const char * key, const std::string & path, std::vector<T> & out)
  {
    if (!node[key]) {
      problem("overlay.structure", path, std::string("missing '") + key + "'");
      return false;
    }
    return list(node[key], key, path, out);
  }

  template<typename T>
  bool optional_list(
    const YAML::Node & node, const char * key, const std::string & path, std::vector<T> & out)
  {
    return node[key] ? list(node[key], key, path, out) : true;
  }

  bool one_of(
    const std::string & value, std::initializer_list<const char *> allowed,
    const std::string & path, const char * field)
  {
    for (const char * name : allowed) {
      if (value == name) {return true;}
    }
    std::string list;
    for (const char * name : allowed) {list += std::string(list.empty() ? "" : ", ") + name;}
    problem("overlay.value", path, std::string("'") + field + "' is '" + value + "', expected " + list);
    return false;
  }

private:
  template<typename T>
  bool convert(const YAML::Node & node, const char * key, const std::string & path, T & out)
  {
    try {
      out = node.as<T>();
      return true;
    } catch (const YAML::Exception &) {
      problem("overlay.structure", path, std::string("'") + key + "' has the wrong type");
      return false;
    }
  }

  template<typename T>
  bool list(const YAML::Node & node, const char * key, const std::string & path, std::vector<T> & out)
  {
    if (!node.IsSequence()) {
      problem("overlay.structure", path, std::string("'") + key + "' must be a list");
      return false;
    }
    bool ok = true;
    for (const auto & item : node) {
      T value{};
      try {
        value = item.as<T>();
        out.push_back(std::move(value));
      } catch (const YAML::Exception &) {
        problem("overlay.structure", path, std::string("'") + key + "' has an item of the wrong type");
        ok = false;
      }
    }
    return ok;
  }

  std::string label_;
  std::vector<Issue> & issues_;
};

std::string item_path(const char * section, std::size_t index, const YAML::Node & node)
{
  std::string path = std::string(section) + "[" + std::to_string(index) + "]";
  if (node.IsMap() && node["id"]) {path += " '" + node["id"].as<std::string>("?") + "'";}
  return path;
}

// Iterate a top-level list section: each element must be a map.
template<typename F>
void each_item(const YAML::Node & root, const char * section, Reader & reader, F && handle)
{
  const YAML::Node list = root[section];
  if (!list) {return;}
  if (!list.IsSequence()) {
    reader.problem("overlay.structure", section, "must be a list");
    return;
  }
  std::size_t index = 0;
  for (const auto & item : list) {
    handle(item, item_path(section, index++, item));
  }
}

}  // namespace

Overlay parse_overlay(const std::string & text, const std::string & label)
{
  std::vector<Issue> issues;
  Reader reader(label, issues);
  YAML::Node root;
  try {
    root = YAML::Load(text);
  } catch (const YAML::Exception & error) {
    throw CourseError({{"overlay.yaml", label + ": YAML error: " + error.what()}});
  }

  Overlay overlay;
  overlay.sha256 = sha256_hex(text);

  if (root.IsNull()) {root = YAML::Node(YAML::NodeType::Map);}
  if (!root.IsMap()) {
    throw CourseError({{"overlay.structure", label + ": top level must be a mapping"}});
  }
  reader.map_with_keys(
    root, "overlay", {"course", "starts", "stop_lines", "signals", "crosswalks", "finish_lines",
      "signs", "parking_bays", "roundabouts", "zones", "closures"});

  // course header
  const YAML::Node course = root["course"];
  if (!course) {
    reader.problem("overlay.structure", "course", "missing 'course' header");
  } else if (reader.map_with_keys(
      course, "course", {"id", "revision", "source", "traffic_side", "graph_sha256"}))
  {
    reader.required(course, "id", "course", overlay.id);
    reader.required(course, "revision", "course", overlay.revision);
    reader.optional(course, "source", "course", overlay.source);
    reader.optional(course, "graph_sha256", "course", overlay.graph_sha256);
    std::string side = "keep_right";
    reader.optional(course, "traffic_side", "course", side);
    if (side == "keep_right") {
      overlay.traffic_side = TrafficSide::KeepRight;
    } else if (side == "keep_left") {
      overlay.traffic_side = TrafficSide::KeepLeft;
    } else {
      reader.problem(
        "overlay.traffic_side", "course", "traffic_side is '" + side + "', expected keep_right or keep_left");
    }
  }

  each_item(root, "starts", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "node", "dx_m", "dy_m", "yaw_rad"})) {return;}
      StartSpec s;
      reader.required(n, "id", path, s.id);
      reader.required(n, "node", path, s.node);
      reader.optional(n, "dx_m", path, s.dx_m);
      reader.optional(n, "dy_m", path, s.dy_m);
      if (n["yaw_rad"]) {
        double yaw = 0.0;
        if (reader.optional(n, "yaw_rad", path, yaw)) {s.yaw_rad = yaw;}
      }
      overlay.starts.push_back(std::move(s));
    });

  each_item(root, "stop_lines", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "edge", "offset_m", "kind", "zone"})) {return;}
      StopLine s;
      reader.required(n, "id", path, s.id);
      reader.required(n, "edge", path, s.edge);
      reader.required(n, "offset_m", path, s.offset_m);
      if (reader.required(n, "kind", path, s.kind)) {
        reader.one_of(s.kind, {"stop", "yield", "signal"}, path, "kind");  // = StopRule
      }
      reader.optional(n, "zone", path, s.zone);
      overlay.stop_lines.push_back(std::move(s));
    });

  each_item(root, "signals", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "stop_line", "movements"})) {return;}
      Signal s;
      reader.required(n, "id", path, s.id);
      reader.required(n, "stop_line", path, s.stop_line);
      if (!n["movements"] || !n["movements"].IsSequence()) {
        reader.problem("overlay.structure", path, "'movements' must be a list");
      } else {
        std::size_t index = 0;
        for (const auto & m : n["movements"]) {
          const std::string mpath = path + ".movements[" + std::to_string(index++) + "]";
          if (!reader.map_with_keys(m, mpath, {"id", "from_edge", "to_edge"})) {continue;}
          SignalMovement mv;
          reader.required(m, "id", mpath, mv.id);
          reader.required(m, "from_edge", mpath, mv.from_edge);
          reader.required(m, "to_edge", mpath, mv.to_edge);
          s.movements.push_back(std::move(mv));
        }
      }
      overlay.signals.push_back(std::move(s));
    });

  each_item(root, "crosswalks", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "edge", "offset_m", "length_m", "zone"})) {return;}
      Crosswalk c;
      reader.required(n, "id", path, c.id);
      reader.required(n, "edge", path, c.edge);
      reader.required(n, "offset_m", path, c.offset_m);
      reader.required(n, "length_m", path, c.length_m);
      reader.optional(n, "zone", path, c.zone);
      overlay.crosswalks.push_back(std::move(c));
    });

  each_item(root, "finish_lines", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "edge", "offset_m"})) {return;}
      FinishLine f;
      reader.required(n, "id", path, f.id);
      reader.required(n, "edge", path, f.edge);
      reader.required(n, "offset_m", path, f.offset_m);
      overlay.finish_lines.push_back(std::move(f));
    });

  each_item(root, "signs", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "type", "edge", "offset_m", "stop_line"})) {return;}
      Sign s;
      reader.required(n, "id", path, s.id);
      reader.required(n, "type", path, s.type);
      reader.required(n, "edge", path, s.edge);
      reader.required(n, "offset_m", path, s.offset_m);
      reader.optional(n, "stop_line", path, s.stop_line);
      overlay.signs.push_back(std::move(s));
    });

  each_item(root, "parking_bays", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(
          n, path, {"id", "edge", "side", "x", "y", "yaw_rad", "length_m", "width_m", "entry"}))
      {return;}
      ParkingBay b;
      reader.required(n, "id", path, b.id);
      reader.required(n, "edge", path, b.edge);
      if (reader.required(n, "side", path, b.side)) {
        reader.one_of(b.side, {"left", "right"}, path, "side");
      }
      reader.required(n, "x", path, b.x);
      reader.required(n, "y", path, b.y);
      reader.required(n, "yaw_rad", path, b.yaw_rad);
      reader.required(n, "length_m", path, b.length_m);
      reader.required(n, "width_m", path, b.width_m);
      b.entry = "either";
      if (reader.optional(n, "entry", path, b.entry)) {
        reader.one_of(b.entry, {"forward", "reverse", "either"}, path, "entry");
      }
      overlay.parking_bays.push_back(std::move(b));
    });

  each_item(root, "roundabouts", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "ring_edges", "ring_zone", "entries", "exits"})) {
        return;
      }
      Roundabout r;
      reader.required(n, "id", path, r.id);
      reader.required_list(n, "ring_edges", path, r.ring_edges);
      reader.optional(n, "ring_zone", path, r.ring_zone);
      for (const char * key : {"entries", "exits"}) {
        auto & target = std::string(key) == "entries" ? r.entries : r.exits;
        if (!n[key]) {continue;}
        if (!n[key].IsSequence()) {
          reader.problem("overlay.structure", path, std::string("'") + key + "' must be a list");
          continue;
        }
        std::size_t index = 0;
        for (const auto & p : n[key]) {
          const std::string ppath = path + "." + key + "[" + std::to_string(index++) + "]";
          const bool entry = std::string(key) == "entries";
          const bool keys_ok = entry ? reader.map_with_keys(p, ppath, {"id", "edge", "zone"}) :
            reader.map_with_keys(p, ppath, {"id", "edge"});
          if (!keys_ok) {continue;}
          RoundaboutPort port;
          reader.required(p, "id", ppath, port.id);
          reader.required(p, "edge", ppath, port.edge);
          if (entry) {reader.optional(p, "zone", ppath, port.zone);}
          target.push_back(std::move(port));
        }
      }
      overlay.roundabouts.push_back(std::move(r));
    });

  each_item(root, "zones", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "kind", "polygon", "edges", "rules"})) {return;}
      Zone z;
      reader.required(n, "id", path, z.id);
      reader.required(n, "kind", path, z.kind);
      reader.optional_list(n, "edges", path, z.edges);
      std::vector<std::vector<double>> points;
      reader.optional_list(n, "polygon", path, points);
      for (const auto & p : points) {
        if (p.size() != 2) {
          reader.problem("overlay.structure", path, "polygon vertices must be [x, y]");
        } else {
          z.polygon.push_back({p[0], p[1]});
        }
      }
      if (n["rules"] && !n["rules"].IsSequence()) {
        reader.problem("overlay.structure", path, "'rules' must be a list");
      } else if (n["rules"]) {
        std::size_t index = 0;
        for (const auto & r : n["rules"]) {
          const std::string rpath = path + ".rules[" + std::to_string(index++) + "]";
          if (!reader.map_with_keys(r, rpath, {"type", "params"})) {continue;}
          ZoneRule rule;
          reader.required(r, "type", rpath, rule.type);
          reader.optional(r, "params", rpath, rule.params);
          z.rules.push_back(std::move(rule));
        }
      }
      overlay.zones.push_back(std::move(z));
    });

  each_item(root, "closures", reader, [&](const YAML::Node & n, const std::string & path) {
      if (!reader.map_with_keys(n, path, {"id", "edges", "active", "reason"})) {return;}
      Closure c;
      reader.required(n, "id", path, c.id);
      reader.required_list(n, "edges", path, c.edges);
      reader.optional(n, "active", path, c.active);
      reader.optional(n, "reason", path, c.reason);
      overlay.closures.push_back(std::move(c));
    });

  // One ID namespace across the whole overlay, so scorers can key by ID alone.
  std::set<std::string> seen;
  auto claim = [&](const std::string & id, const std::string & what) {
      if (id.empty()) {return;}
      if (!seen.insert(id).second) {
        reader.problem("overlay.duplicate_id", what, "id '" + id + "' is used more than once");
      }
    };
  for (const auto & i : overlay.starts) {claim(i.id, "start");}
  for (const auto & i : overlay.stop_lines) {claim(i.id, "stop line");}
  for (const auto & i : overlay.signals) {
    claim(i.id, "signal");
    for (const auto & m : i.movements) {claim(m.id, "signal movement");}
  }
  for (const auto & i : overlay.crosswalks) {claim(i.id, "crosswalk");}
  for (const auto & i : overlay.finish_lines) {claim(i.id, "finish line");}
  for (const auto & i : overlay.signs) {claim(i.id, "sign");}
  for (const auto & i : overlay.parking_bays) {claim(i.id, "parking bay");}
  for (const auto & i : overlay.roundabouts) {
    claim(i.id, "roundabout");
    for (const auto & p : i.entries) {claim(p.id, "roundabout entry");}
    for (const auto & p : i.exits) {claim(p.id, "roundabout exit");}
  }
  for (const auto & i : overlay.zones) {claim(i.id, "zone");}
  for (const auto & i : overlay.closures) {claim(i.id, "closure");}

  if (!issues.empty()) {throw CourseError(std::move(issues));}
  return overlay;
}

Overlay load_overlay_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw CourseError({{"overlay.unreadable", "cannot read overlay file " + path}});
  }
  std::ostringstream bytes;
  bytes << in.rdbuf();
  return parse_overlay(bytes.str(), path);
}

}  // namespace uamc_course
