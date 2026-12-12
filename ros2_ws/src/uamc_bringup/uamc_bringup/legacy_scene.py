"""Read the `scene` block of an archived recording (made before the session scene was derived).

LEGACY, READ-ONLY, FOR ARCHIVES ONLY. Until T8f-d step 4 a session copied one of two scene JSON
files (`practice.json`, `basic_practice.json`) into `session.json`. The recordings made then (the
retained S6/S7 evidence that `test-scorer-compat.sh` re-scores, and any older run) hold that block:
revision `qualification_practice_1` or `basic_practice_1`, lane segments with arcs, and no names for
the overlay items. Since then the scene is derived from the practice course's snapshot and manifest
(`uamc_sim.practice_scene`), and its `basic.events` names the overlay items the Basic events are
about.

`recorded_scene(settings)` is the one reader the scorers use for a recording's scene: a derived scene
is returned as recorded, an archived one goes through `legacy_scene`, which gives it the older fixed
event names so that one set of evaluators scores both and an archive's verdicts do not move.

Remove this module (and `test_legacy_scene.py`) once archived recordings decode from frozen schemas
and are scored by a frozen tool; the archived scorer comparison (docs/archive/scorer-regression.md)
is the check that it can go.
"""
from copy import deepcopy

# The scene revisions that were copied from the scene JSON files: the only blocks that are legacy.
LEGACY_REVISIONS = frozenset({'qualification_practice_1', 'basic_practice_1'})

# The names the older fixed Basic scene gave the events about its marks (a derived scene uses the
# overlay IDs of its stop line, crosswalk and finish line).
LEGACY_EVENT_NAMES = {'stop_line': 'stop_line', 'crosswalk': 'crosswalk', 'finish': 'finish_band'}


def legacy_scene(scene):
    """A copy of an archived scene block in the shape of a derived one: the Basic block gains
    `events`. Nothing else is changed (its lane may hold `arc` segments, which the scorers' course
    position reads). A block that is not one of the two archived revisions is refused."""
    if scene.get('scene_revision') not in LEGACY_REVISIONS:
        raise ValueError(f"Not an archived scene block: revision {scene.get('scene_revision')!r}; "
                         f'expected one of {sorted(LEGACY_REVISIONS)}')
    result = deepcopy(scene)
    if 'basic' in result:
        result['basic']['events'] = dict(LEGACY_EVENT_NAMES)
    return result


def recorded_scene(settings):
    """The scene of a recording (its `session.json` settings) as the scorers read it."""
    scene = settings['scene']
    if scene.get('scene_revision') in LEGACY_REVISIONS:
        return legacy_scene(scene)
    return scene
