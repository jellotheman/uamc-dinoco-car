#include "uamc_sim/session_guard.hpp"

#include <fstream>
#include <sstream>

#include <yaml-cpp/yaml.h>

namespace uamc_sim
{

std::string sim_session_refusal(const std::string & session_json)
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
           "', not 'Simulation'; the truth observer is simulation only";
  }
  return "";
}

std::string sim_session_file_refusal(const std::string & path)
{
  std::ifstream file(path);
  if (path.empty() || !file) {
    return "no readable session file ('" + path + "'); the truth observer needs a simulation session";
  }
  std::stringstream text;
  text << file.rdbuf();
  return sim_session_refusal(text.str());
}

}  // namespace uamc_sim
