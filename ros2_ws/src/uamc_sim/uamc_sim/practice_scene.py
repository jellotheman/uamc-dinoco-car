"""The session scene of Qualification and Basic Heat, derived from the course snapshot and the manifest.

Until T8f-d the session read two JSON copies of the courses (`practice.json`, `basic_practice.json`).
Now the lane, the spawn, the stop line, the crossing, the finish and the conflict area come from the
practice course's GraphML and overlay (the snapshot `course_export` writes), the paint, props and
dimensions from the course's scene manifest (`config/course_<name>.json`), and the Basic task's own
numbers from the manifest's `basic_task` block. Nothing here is a default: a missing item is refused.

The result is the `scene` block a session records (`session.json`), the same shape the scorers, the
operator and the effective session have always read, so a recording scores later whatever is
installed. Two things are new in it. The lane is one straight segment per graph edge (an arc drawn
as chords stays chords; the older scene's `arc` segments are read by the scorers for archives only).
And `basic.events` names the overlay items the Basic events are about, which is how a scorer keys
its events by overlay ID (`uamc_bringup.legacy_scene` gives an archived scene the older names).
"""
import math
from pathlib import Path

from ament_index_python.packages import get_package_share_path

from uamc_sim import course_world
from uamc_sim.course_world import CourseWorld, SceneError, lane_chain, load_installed_scene, start_pose

# The manifest's style names the marks a run draws; the scene says it as `basic.marks`.
MARKS = {'basic_colour': 'colour', 'basic_white': 'white'}


def practice_scene(name, sim_share=None):
    """The scene of the named practice course ('qualification' or 'basic') built from the installed
    course data, the way a session start builds it."""
    manifest, snapshot, _ = load_installed_scene(name, sim_share)
    return derive_scene(manifest, snapshot)


def practice_view(manifest, snapshot, sim_share=None):
    """`course_view.json`'s document for a practice course (what the operator draws: the lane, the
    stop line, crossing and finish, no route). A session writes it beside `session.json`."""
    share = Path(sim_share) if sim_share else get_package_share_path('uamc_sim')
    return course_world.course_view_document(
        snapshot, manifest, share / 'worlds/practice_base.sdf', share / 'textures',
        variant={'obstacle': 'absent', 'crossing': 'clear'})


def derive_scene(manifest, snapshot):
    """The scene block of a practice session: see the module docstring."""
    world = CourseWorld(snapshot, manifest)
    if course_world.is_course_scene(manifest):
        raise SceneError('A practice scene is derived from a practice course, not a course scene')
    paint = manifest['lane_paint']
    start = start_pose(snapshot, manifest)
    scene = {
        'scene_revision': manifest['scene_revision'],
        'world': manifest['world'],
        'spawn': {key: start[key] for key in ('x', 'y', 'z', 'yaw')},
        'clear_lane_width_m': paint['clear_lane_width_m'],
        'paint_width_m': paint['paint_width_m'],
        'segments': _segments(world),
        'obstacles': {**manifest['props']['obstacles'], 'absent': None},
    }
    if 'basic_task' in manifest:
        scene['basic'] = _basic(world, manifest)
    return scene


def _segments(world):
    """The lane as one straight per graph edge, from the lane's first node to its last."""
    chain, points = lane_chain(world)
    segments = []
    for edge, a, b in zip(chain, points, points[1:]):
        heading = math.atan2(b[1] - a[1], b[0] - a[0])
        segments.append({'kind': 'straight', 'start': [a[0], a[1], heading], 'end': [b[0], b[1], heading],
                         'length_m': math.dist(a, b)})
    return segments


def _only(items, what):
    if len(items) != 1:
        raise SceneError(f'A Basic course has exactly one {what}, the overlay lists {len(items)}')
    return items[0]


def _basic(world, manifest):
    snapshot = world.snapshot
    stop_line = _only(snapshot['stop_lines'], 'stop line')
    crosswalk = _only(snapshot['crosswalks'], 'crosswalk')
    finish = _only(snapshot['finish_lines'], 'finish line')
    area = _only([z for z in snapshot['zones'] if z['kind'] == 'conflict_area'], 'conflict area')
    line_x = world.landmarks[stop_line['id']]['x']
    crosswalk_x = world.landmarks[crosswalk['id']]['x']
    area_x = [corner[0] for corner in area['polygon']]
    if abs(min(area_x) - line_x) > 1e-9:
        raise SceneError(f"The conflict area '{area['id']}' must start at the stop line "
                         f"'{stop_line['id']}' (x {line_x}), it starts at x {min(area_x)}")
    marks = manifest['marks']
    props = manifest['props']['crossing']
    task = {key: value for key, value in manifest['basic_task'].items() if key != 'comment'}
    return {
        'stop_line_x_m': line_x,
        'intersection_exit_x_m': max(area_x),
        'crosswalk_x_m': crosswalk_x,
        'crosswalk_exit_x_m': crosswalk_x + crosswalk['length_m'],
        'finish_x_m': world.landmarks[finish['id']]['x'],
        **task,
        'marks': MARKS[manifest['style']],
        'mark_width_m': marks['width_m'],
        'mark_length_m': marks['length_m'],
        'white_crosswalk': dict(marks['white']['crosswalk_stripes']),
        'crossing_occupant': props['occupied'],
        'crossing_occluder': props['occluded'],
        'conflict_zones': {'intersection': area['id'], 'crosswalk': crosswalk['id']},
        'events': {'stop_line': stop_line['id'], 'crosswalk': crosswalk['id'], 'finish': finish['id']},
    }
