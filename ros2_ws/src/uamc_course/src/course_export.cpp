// Writes the course snapshot of a GraphML file plus an overlay as JSON, for the
// sim world writer (Python). Sim-tool only: nothing on the car runs it.
#include <fstream>
#include <iostream>
#include <sstream>
#include <string>

#include "uamc_course/error.hpp"
#include "uamc_course/reference.hpp"
#include "uamc_course/snapshot_json.hpp"

int main(int argc, char ** argv)
{
  std::string graph, overlay, out;
  uamc_course::PlannedRoute route;
  uamc_course::ReferenceConfig reference;
  bool has_route = false;
  bool has_radius = false;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const bool has_value = i + 1 < argc;
    if (arg == "--graph" && has_value) {
      graph = argv[++i];
    } else if (arg == "--overlay" && has_value) {
      overlay = argv[++i];
    } else if (arg == "--out" && has_value) {
      out = argv[++i];
    } else if (arg == "--route-start" && has_value) {
      route.start_id = argv[++i];
      has_route = true;
    } else if (arg == "--route-via" && has_value) {
      std::stringstream list(argv[++i]);
      for (std::string node; std::getline(list, node, ',');) {
        if (!node.empty()) {route.via.push_back(node);}
      }
    } else if (arg == "--route-to" && has_value) {
      route.to = argv[++i];
    } else if (arg == "--min-radius" && has_value) {
      reference.min_radius_m = std::stod(argv[++i]);
      has_radius = true;
    } else if (arg == "--spacing" && has_value) {
      reference.spacing_m = std::stod(argv[++i]);
    } else {
      std::cerr << "usage: course_export --graph FILE.graphml --overlay FILE.yaml [--out FILE.json]\n"
        "  [--route-start START_ID --route-via NODE,NODE --route-to NODE --min-radius METRES [--spacing METRES]]\n";
      return 2;
    }
  }
  if (graph.empty() || overlay.empty()) {
    std::cerr << "course_export: --graph and --overlay are required\n";
    return 2;
  }
  try {
    const auto course = uamc_course::CourseSnapshot::build(
      uamc_course::load_graphml_file(graph), uamc_course::load_overlay_file(overlay));
    if (has_route && (route.start_id.empty() || route.to.empty())) {
      std::cerr << "course_export: --route-start and --route-to go together\n";
      return 2;
    }
    if (has_route && !has_radius) {
      std::cerr << "course_export: a route needs --min-radius (the car's minimum turning radius)\n";
      return 2;
    }
    const std::string json = has_route ? uamc_course::snapshot_to_json(*course, route, reference) :
      uamc_course::snapshot_to_json(*course);
    if (out.empty()) {
      std::cout << json;
    } else {
      std::ofstream file(out, std::ios::binary);
      file << json;
      if (!file) {
        std::cerr << "course_export: cannot write " << out << "\n";
        return 1;
      }
    }
  } catch (const std::exception & error) {
    std::cerr << "course_export: " << error.what() << "\n";
    return 1;
  }
  return 0;
}
