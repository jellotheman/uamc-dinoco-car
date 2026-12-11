#include "uamc_sim_guard/session_guard.hpp"

#include <fstream>
#include <sstream>
#include <stdexcept>

#include <yaml-cpp/yaml.h>

namespace uamc_sim_guard
{

std::string refusal(const std::string & session_json)
{
  YAML::Node session;
  try {
    session = YAML::Load(session_json);
  } catch (const YAML::Exception & error) {
    return std::string("the session file is not readable: ") + error.what();
  }
  if (!session.IsMap()) {
    return "the session file is not a mapping";
  }
  const YAML::Node environment = session["environment"];
  if (!environment || !environment.IsScalar()) {
    return "the session file does not say what environment it runs in";
  }
  if (environment.as<std::string>() != "Simulation") {
    return "the session environment is '" + environment.as<std::string>() +
           "', not 'Simulation'; this node is simulation only";
  }
  return "";
}

std::string file_refusal(const std::string & path)
{
  std::ifstream file(path);
  if (path.empty() || !file) {
    return "no readable session file ('" + path + "'); this node needs a simulation session";
  }
  std::stringstream text;
  text << file.rdbuf();
  return refusal(text.str());
}

void require_simulation(const std::string & node_name, const std::string & session_file, bool use_sim_time)
{
  if (const std::string why = file_refusal(session_file); !why.empty()) {
    throw std::runtime_error(node_name + " refuses to start: " + why);
  }
  if (!use_sim_time) {
    throw std::runtime_error(node_name + " refuses to start: it needs use_sim_time");
  }
}

}  // namespace uamc_sim_guard
