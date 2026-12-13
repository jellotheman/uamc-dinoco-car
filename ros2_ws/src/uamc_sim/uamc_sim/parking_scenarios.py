"""Sim-only parking scenarios, recorded in the course session.

Each case parks box cars in the neighbours of the assigned bay (and in the bay itself in the
`occupied` case) and tells the truth observer which bays are taken. The `uncertain` case leaves
the bay free but has the observer unable to tell, so the car must not enter.
"""
from copy import deepcopy
import math

from uamc_sim.course_world import task_start

CASES = ('free', 'occupied', 'uncertain')


def _check(case):
    if case not in CASES:
        raise ValueError(f'unknown parking scenario {case!r}')


def _occupied(config, case):
    return [*config['neighbours'], *([config['bay']] if case == 'occupied' else [])]


def manifest_for_case(manifest, snapshot, case):
    """A copy of the manifest with the task's start and route and the case's parked cars (boxes
    named `parked_<bay id>`, in the bay's pose, for the world writer)."""
    _check(case)
    config = manifest['parking']
    bays = {bay['id']: bay for bay in snapshot['parking_bays']}
    result = deepcopy(manifest)
    result['start'] = task_start(manifest, 'parking')
    result['route'] = {'via': list(config['route_via']), 'to': config['route_to']}
    target = bays[config['bay']]

    def car(bay_id):
        bay = bays[bay_id]
        # Neighbours stand toward the far end of their bays (the car's arcs swing past the bay);
        # a car in the bay itself is centred.
        away = 0.0 if bay_id == config['bay'] else math.copysign(
            config['car_offset_m'],
            (bay['x'] - target['x']) * math.cos(bay['yaw_rad']) + (bay['y'] - target['y']) * math.sin(bay['yaw_rad']))
        return {'name': f'parked_{bay_id}', 'size_m': list(config['car_size_m']),
                'pose': [bay['x'] + away * math.cos(bay['yaw_rad']), bay['y'] + away * math.sin(bay['yaw_rad']),
                         bay['yaw_rad']]}

    result['parked_cars'] = [car(bay_id) for bay_id in _occupied(config, case)]
    return result


def observer_for_case(parameters, manifest, case):
    _check(case)
    config = manifest['parking']
    result = dict(parameters)
    result['occupied_bays'] = _occupied(config, case)
    if case == 'uncertain':
        result['unknown_bays'] = [config['bay']]
    return result
