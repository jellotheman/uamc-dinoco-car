# Simulation guard (`uamc_sim_guard`)

D11: a node that exists only for the simulator (it reads the simulator's ground truth, or drives
the car outside the motion authority) must refuse to start anywhere else. This package is the one
place that rule is written. It has no ROS dependency.

| Call | Language | Meaning |
| --- | --- | --- |
| `uamc_sim_guard::require_simulation(node_name, session_file, use_sim_time)` | C++ (`uamc_sim_guard/session_guard.hpp`) | Throws `std::runtime_error` unless the session file's `environment` is exactly `Simulation` and the node runs on simulation time. |
| `uamc_sim_guard.require_simulation(node_name, session_file, use_sim_time)` | Python | The same, raising `RuntimeError`. |
| `refusal(text)` / `file_refusal(path)` | both | Why a session may not start a sim-only node, or an empty string. |

The two languages are two implementations of one contract, pinned by the same cases in
`test/test_session_guard.cpp` and `test/test_session_guard.py`. A missing or unreadable file, a
`Physical` session, any other value and a file that is not a JSON object all refuse.

Callers: the truth observer and the light scheduler (`uamc_sim`) and the route driver
(`uamc_mission`, simulation only). Every sim-only node calls it first; the launch layer's own
refusals (`practice.launch.py environment:=physical` refuses `course:=`) are a second line, not a
substitute.
