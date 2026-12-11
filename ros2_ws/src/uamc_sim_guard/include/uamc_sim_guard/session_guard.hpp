#pragma once

#include <string>

namespace uamc_sim_guard
{

/// Why a node that exists only for the simulator (D11) must not start with this session file
/// text, or an empty string when it may. Only a session whose `environment` is exactly
/// "Simulation" may. A missing key, any other value, and text that is not a JSON object all refuse.
std::string refusal(const std::string & session_json);

/// Same, reading the file; an empty path or an unreadable file refuses.
std::string file_refusal(const std::string & path);

/// The guard every sim-only C++ node calls first: throws std::runtime_error
/// ("<node_name> refuses to start: <why>") unless the session file says Simulation and the node
/// runs on simulation time (`use_sim_time`). The Python twin is `uamc_sim_guard.require_simulation`.
void require_simulation(const std::string & node_name, const std::string & session_file, bool use_sim_time);

}  // namespace uamc_sim_guard
