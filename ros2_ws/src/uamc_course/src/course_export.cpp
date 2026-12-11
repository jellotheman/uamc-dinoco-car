// Writes the course snapshot of a GraphML file plus an overlay as JSON, for the
// sim world writer (Python). Sim-tool only: nothing on the car runs it.
#include <fstream>
#include <iostream>
#include <string>

#include "uamc_course/error.hpp"
#include "uamc_course/snapshot_json.hpp"

int main(int argc, char ** argv)
{
  std::string graph, overlay, out;
  for (int i = 1; i < argc; ++i) {
    const std::string arg = argv[i];
    const bool has_value = i + 1 < argc;
    if (arg == "--graph" && has_value) {
      graph = argv[++i];
    } else if (arg == "--overlay" && has_value) {
      overlay = argv[++i];
    } else if (arg == "--out" && has_value) {
      out = argv[++i];
    } else {
      std::cerr << "usage: course_export --graph FILE.graphml --overlay FILE.yaml [--out FILE.json]\n";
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
    const std::string json = uamc_course::snapshot_to_json(*course);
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
