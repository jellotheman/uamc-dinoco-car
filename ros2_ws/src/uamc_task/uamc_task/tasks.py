"""The task registry as the launch layer reads it.

The C++ definitions in `uamc_task` are the one place a task is described; the build writes them to
`share/uamc_task/tasks.json` and this module, which `uamc_task` installs, reads that file. Launch
files, the session validator and the simulator ask it what a task needs instead of comparing task
names.
"""
from functools import lru_cache
import json
from pathlib import Path

from ament_index_python.packages import get_package_share_directory


@lru_cache(maxsize=1)
def _registry():
    path = Path(get_package_share_directory('uamc_task')) / 'tasks.json'
    return {entry['id']: entry for entry in json.loads(path.read_text())['tasks']}


def known_ids():
    """The task IDs, in definition order (the action goal's task string)."""
    return tuple(_registry())


def launch_names():
    """Every name the launch `task` argument accepts: the IDs and the aliases."""
    return tuple(name for entry in _registry().values() for name in (entry['id'], *entry['aliases']))


def find(name):
    """The registry entry for a task ID or alias, or None."""
    for entry in _registry().values():
        if name == entry['id'] or name in entry['aliases']:
            return entry
    return None


def canonical(name):
    """The task ID for a launch name ("qualification" is `obstacle_stop`); unknown names pass."""
    entry = find(name)
    return entry['id'] if entry else name


def course_marks(name):
    """Whether the task's scene and recording carry the Basic course marks."""
    entry = find(name)
    return bool(entry and entry['course_marks'])


def physical(name):
    """Whether the task can run on the car today."""
    entry = find(name)
    return bool(entry and entry['physical'])


def capabilities(name):
    """Required provider capabilities, in admission check order."""
    entry = find(name)
    return tuple(entry['capabilities']) if entry else ()


def bay_pose(name):
    """The task's provisional bay-pose finish criteria (`min_clearance_m`, `max_heading_deg`), or
    None for a task that does not finish on a bay. The C++ definition is their only owner."""
    entry = find(name)
    return entry.get('bay_pose') if entry else None


def route(name):
    """Whether the task drives a planned course route from a declared start (the sim route tasks);
    Qualification and Basic run on fixed scenes."""
    entry = find(name)
    return bool(entry and entry['route'])


def start_id(name):
    """The overlay start the task is placed at by default (D12), or None for a task without one. A
    scene manifest may override it for its course."""
    entry = find(name)
    return (entry.get('start_id') or None) if entry else None
