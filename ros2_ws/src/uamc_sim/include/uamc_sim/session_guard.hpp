#pragma once

#include <string>

namespace uamc_sim
{

/// The truth observer's hard guard (D11). It may only run in a session that says it is a
/// simulation: the session file's `environment` must be exactly "Simulation". Returns an empty
/// string when it may start, else the reason it must not. A missing, unreadable or malformed
/// file, a physical session, and any other value all refuse.
std::string sim_session_refusal(const std::string & session_json);

/// Reads the file first; an unreadable file refuses.
std::string sim_session_file_refusal(const std::string & path);

}  // namespace uamc_sim
