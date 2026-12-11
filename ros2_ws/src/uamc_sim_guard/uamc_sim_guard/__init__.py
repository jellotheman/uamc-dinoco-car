"""The guard every simulation-only node calls first (D11); the C++ twin is session_guard.hpp.

Both read the session file the run writes: only `"environment": "Simulation"` may start a
sim-only node, and the node must run on simulation time.
"""
import json


def refusal(session_text):
    """Why a sim-only node must not start with this session file text, or '' when it may."""
    try:
        session = json.loads(session_text)
    except ValueError as error:
        return f'the session file is not readable: {error}'
    if not isinstance(session, dict):
        return 'the session file is not a mapping'
    environment = session.get('environment')
    if not isinstance(environment, str):
        return 'the session file does not say what environment it runs in'
    if environment != 'Simulation':
        return f"the session environment is '{environment}', not 'Simulation'; this node is simulation only"
    return ''


def file_refusal(path):
    """The same, reading the file; an empty path or an unreadable file refuses."""
    try:
        with open(path, encoding='utf-8') as file:
            text = file.read()
    except (OSError, TypeError):
        return f"no readable session file ('{path}'); this node needs a simulation session"
    return refusal(text)


def require_simulation(node_name, session_file, use_sim_time):
    """Raise RuntimeError unless the session file says Simulation and `use_sim_time` is set."""
    why = file_refusal(session_file)
    if why:
        raise RuntimeError(f'{node_name} refuses to start: {why}')
    if not use_sim_time:
        raise RuntimeError(f'{node_name} refuses to start: it needs use_sim_time')
