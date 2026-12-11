#include <tinyxml2.h>

#include <cctype>
#include <cerrno>
#include <cmath>
#include <cstdlib>
#include <fstream>
#include <set>
#include <sstream>
#include <unordered_map>
#include <unordered_set>

#include "uamc_course/error.hpp"
#include "uamc_course/graph.hpp"
#include "uamc_course/sha256.hpp"

namespace uamc_course
{
namespace
{

struct KeyInfo
{
  std::string domain;  // "node", "edge", "all"
  std::string name;
  std::string default_value;
  bool has_default = false;
};

bool parse_double(const std::string & text, double & out)
{
  if (text.empty()) {return false;}
  char * end = nullptr;
  errno = 0;
  const double value = std::strtod(text.c_str(), &end);
  if (errno != 0 || end == text.c_str() || *end != '\0' || !std::isfinite(value)) {return false;}
  out = value;
  return true;
}

bool parse_edge_id(const std::string & text, long long & out)
{
  if (text.empty()) {return false;}
  char * end = nullptr;
  errno = 0;
  const long long value = std::strtoll(text.c_str(), &end, 10);
  if (errno != 0 || end == text.c_str() || *end != '\0') {return false;}
  out = value;
  return true;
}

// The TechFest file writes Python-style "True"/"False"; GraphML says "true".
bool parse_bool(const std::string & text, bool & out)
{
  std::string lower = text;
  for (char & c : lower) {c = static_cast<char>(std::tolower(static_cast<unsigned char>(c)));}
  if (lower == "true" || lower == "1") {out = true; return true;}
  if (lower == "false" || lower == "0") {out = false; return true;}
  return false;
}

const char * text_of(const tinyxml2::XMLElement * element)
{
  const char * text = element->GetText();
  return text != nullptr ? text : "";
}

}  // namespace

GraphData parse_graphml(const std::string & xml, const std::string & label)
{
  std::vector<Issue> issues;
  auto fail = [&](const std::string & code, const std::string & message) {
      issues.push_back({code, label + ": " + message});
    };

  tinyxml2::XMLDocument doc;
  if (doc.Parse(xml.data(), xml.size()) != tinyxml2::XML_SUCCESS) {
    fail("graph.xml", std::string("XML error: ") + doc.ErrorStr());
    throw CourseError(std::move(issues));
  }
  const auto * root = doc.FirstChildElement("graphml");
  const auto * graph_element = root != nullptr ? root->FirstChildElement("graph") : nullptr;
  if (graph_element == nullptr) {
    fail("graph.no_graph", "no <graphml><graph> element");
    throw CourseError(std::move(issues));
  }

  std::map<std::string, KeyInfo> keys;
  for (const auto * key = root->FirstChildElement("key"); key != nullptr;
    key = key->NextSiblingElement("key"))
  {
    const char * id = key->Attribute("id");
    if (id == nullptr) {continue;}
    KeyInfo info;
    info.domain = key->Attribute("for") != nullptr ? key->Attribute("for") : "all";
    info.name = key->Attribute("attr.name") != nullptr ? key->Attribute("attr.name") : id;
    if (const auto * def = key->FirstChildElement("default")) {
      info.default_value = text_of(def);
      info.has_default = true;
    }
    keys[id] = info;
  }

  GraphData graph;
  graph.label = label;
  graph.sha256 = sha256_hex(xml);

  auto read_data = [&](const tinyxml2::XMLElement * element, const std::string & domain,
    const std::string & what) {
      std::map<std::string, std::string> values;
      for (const auto & [key_id, key] : keys) {
        if (key.has_default && (key.domain == domain || key.domain == "all")) {
          values[key.name] = key.default_value;
        }
      }
      for (const auto * data = element->FirstChildElement("data"); data != nullptr;
        data = data->NextSiblingElement("data"))
      {
        const char * key_id = data->Attribute("key");
        const auto it = key_id != nullptr ? keys.find(key_id) : keys.end();
        if (it == keys.end()) {
          fail("graph.key", what + " uses undeclared data key '" +
            (key_id != nullptr ? key_id : "") + "'");
          continue;
        }
        values[it->second.name] = text_of(data);
      }
      return values;
    };

  std::unordered_set<NodeId> node_ids;
  for (const auto * node = graph_element->FirstChildElement("node"); node != nullptr;
    node = node->NextSiblingElement("node"))
  {
    const char * id = node->Attribute("id");
    if (id == nullptr || *id == '\0') {
      fail("graph.node_id", "a <node> has no id");
      continue;
    }
    const std::string what = std::string("node ") + id;
    if (!node_ids.insert(id).second) {
      fail("graph.node_duplicate", what + " appears more than once");
      continue;
    }
    const auto values = read_data(node, "node", what);
    Node entry;
    entry.id = id;
    const auto xi = values.find("x");
    const auto yi = values.find("y");
    if (xi == values.end() || yi == values.end() || !parse_double(xi->second, entry.x) ||
      !parse_double(yi->second, entry.y))
    {
      fail("graph.node_coordinate", what + " needs finite numeric x and y");
      continue;
    }
    graph.nodes.push_back(std::move(entry));
  }

  std::unordered_set<EdgeId> edge_ids;
  long long ordinal = 0;
  for (const auto * edge = graph_element->FirstChildElement("edge"); edge != nullptr;
    edge = edge->NextSiblingElement("edge"), ++ordinal)
  {
    const char * source = edge->Attribute("source");
    const char * target = edge->Attribute("target");
    const char * id_text = edge->Attribute("id");
    long long id = kAutoEdgeIdBase + ordinal;
    std::string what = "edge #" + std::to_string(ordinal) + " (" +
      (source != nullptr ? source : "?") + " -> " + (target != nullptr ? target : "?") + ")";
    bool good = true;
    if (id_text != nullptr && !parse_edge_id(id_text, id)) {
      fail("graph.edge_id", what + " has a non-integer id '" + id_text + "'");
      good = false;
    } else if (id < 0 || id > kMaxEdgeId) {
      fail("graph.edge_id", what + " id " + std::to_string(id) + " is outside 0.." +
        std::to_string(kMaxEdgeId));
      good = false;
    } else if (!edge_ids.insert(static_cast<EdgeId>(id)).second) {
      fail("graph.edge_duplicate_id", what + " repeats edge id " + std::to_string(id));
      good = false;
    }
    if (source == nullptr || target == nullptr || !node_ids.count(source) ||
      !node_ids.count(target))
    {
      fail("graph.edge_endpoint", what + " names a node that does not exist");
      good = false;
    }
    const auto values = read_data(edge, "edge", what);
    Edge entry;
    const auto dotted = values.find("dotted");
    if (dotted != values.end() && !parse_bool(dotted->second, entry.dotted)) {
      fail("graph.dotted", what + " has a non-boolean dotted value '" + dotted->second + "'");
      good = false;
    }
    if (!good) {continue;}
    entry.id = static_cast<EdgeId>(id);
    entry.from = source;
    entry.to = target;
    entry.attributes = values;
    graph.edges.push_back(std::move(entry));
  }

  if (!issues.empty()) {throw CourseError(std::move(issues));}

  std::unordered_map<NodeId, const Node *> by_id;
  for (const auto & node : graph.nodes) {by_id[node.id] = &node;}
  for (auto & edge : graph.edges) {
    const Node & a = *by_id.at(edge.from);
    const Node & b = *by_id.at(edge.to);
    edge.length_m = std::hypot(b.x - a.x, b.y - a.y);
  }
  return graph;
}

GraphData load_graphml_file(const std::string & path)
{
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    throw CourseError({{"graph.unreadable", "cannot read GraphML file " + path}});
  }
  std::ostringstream bytes;
  bytes << in.rdbuf();
  return parse_graphml(bytes.str(), path);
}

}  // namespace uamc_course
