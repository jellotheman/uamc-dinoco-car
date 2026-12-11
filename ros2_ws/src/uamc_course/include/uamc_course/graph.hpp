#pragma once

#include <charconv>
#include <cstdint>
#include <map>
#include <optional>
#include <string>
#include <vector>

namespace uamc_course
{

using NodeId = std::string;  ///< As written in the file. Never derived from position.
using EdgeId = std::int32_t;  ///< 0..kMaxEdgeId (Nav2 Route Server stores uint16).

constexpr EdgeId kMaxEdgeId = 65535;

/// An edge ID as ROS messages carry it (`RouteProgress.edge_id`, `TaskState`): decimal text. The
/// one parse of it; empty unless the whole text is a number in 0..kMaxEdgeId.
inline std::optional<EdgeId> parse_edge_id(const std::string & text)
{
  EdgeId id = 0;
  const auto parsed = std::from_chars(text.data(), text.data() + text.size(), id);
  if (text.empty() || parsed.ec != std::errc{} || parsed.ptr != text.data() + text.size() ||
    id < 0 || id > kMaxEdgeId)
  {
    return std::nullopt;
  }
  return id;
}

inline std::string edge_id_text(EdgeId id) {return std::to_string(id);}
/// GraphML edges carry no id in the TechFest file. Such an edge gets
/// kAutoEdgeIdBase + its zero-based position among the file's <edge> elements,
/// so IDs are stable for a given file (pin the file by SHA-256) and cannot be
/// confused with the node numbers. A file may instead give an integer `id`
/// attribute on each edge.
constexpr EdgeId kAutoEdgeIdBase = 1000;

struct Node
{
  NodeId id;
  double x = 0.0;  ///< metres, y up
  double y = 0.0;
};

struct Edge
{
  EdgeId id = 0;
  NodeId from;
  NodeId to;
  bool dotted = false;
  double length_m = 0.0;
  /// True once the traffic side reversed this edge (from/to are swapped; the
  /// id still names the same drawn segment).
  bool reversed = false;
  std::map<std::string, std::string> attributes;  ///< every <data> value, by attr.name
};

/// The route graph exactly as published, before any traffic-side change.
struct GraphData
{
  std::vector<Node> nodes;
  std::vector<Edge> edges;
  std::string sha256;  ///< of the input bytes
  std::string label;  ///< path or caller-chosen name, for messages
};

/// Parse GraphML text (tinyxml2). Every structural problem is collected and
/// thrown together as a CourseError. Co-located nodes stay distinct.
GraphData parse_graphml(const std::string & xml, const std::string & label);

/// Read a file and parse it. Throws CourseError ("graph.unreadable") if it
/// cannot be read.
GraphData load_graphml_file(const std::string & path);

}  // namespace uamc_course
