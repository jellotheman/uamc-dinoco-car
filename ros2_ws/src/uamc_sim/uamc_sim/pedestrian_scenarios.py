"""Sim-only pedestrian with a body (S-12): a doll-sized static box standing in a crosswalk.

The box has a collision, so the simulated 2-D LiDAR returns it (its top is above the scan plane,
`laser_z` in config/profile.yaml), and the truth observer reports the crosswalk's zone occupied.
It is static: it never steps on or leaves. For a zone that becomes occupied from a time without a
body, use the observer's `occupied_from_*` parameters. No existing case places one; a scenario
opts in by calling both helpers:

    manifest = pedestrian_scenarios.manifest_with_pedestrian(manifest, snapshot, 'cw_junction_south')
    observer = pedestrian_scenarios.observer_with_pedestrian(observer, snapshot, 'cw_junction_south')
"""
from copy import deepcopy
import math

KERB_ZONE_HALF_WIDTH_M = 0.30

DOLL_SIZE_M = (0.05, 0.05, 0.25)  # taller than the scan plane (laser_z 0.215 m)


def _crosswalk(snapshot, crosswalk_id):
    for crosswalk in snapshot['crosswalks']:
        if crosswalk['id'] == crosswalk_id:
            return crosswalk
    raise ValueError(f'unknown crosswalk {crosswalk_id!r}')


def manifest_with_pedestrian(manifest, snapshot, crosswalk_id, name='pedestrian', along_m=None,
                             left_m=0.0, size_m=DOLL_SIZE_M):
    """A copy of the manifest with one more entry in `pedestrians`: a box standing on the lane
    centre of the crosswalk, `along_m` from its near edge (default: its middle), `left_m` to the left. The world writer
    draws each entry as a static box with collision."""
    crosswalk = _crosswalk(snapshot, crosswalk_id)
    landmark = next(m for m in snapshot['landmarks'] if m['id'] == crosswalk_id)
    along = crosswalk['length_m'] / 2 if along_m is None else float(along_m)
    if not 0.0 < along < crosswalk['length_m']:
        raise ValueError(f'{along} m is outside crosswalk {crosswalk_id!r}')
    if abs(left_m) > KERB_ZONE_HALF_WIDTH_M:
        raise ValueError("outside the crosswalk's zone")
    yaw = landmark['yaw_rad']
    result = deepcopy(manifest)
    result['pedestrians'] = [*result.get('pedestrians', []), {
        'name': name, 'size_m': list(size_m),
        'pose': [landmark['x'] + along * math.cos(yaw) - left_m * math.sin(yaw), landmark['y'] + along * math.sin(yaw) + left_m * math.cos(yaw), yaw]}]
    return result


def observer_with_pedestrian(parameters, snapshot, crosswalk_id):
    """The truth observer's parameters with the crosswalk's zone occupied (a static body is there
    for the whole run)."""
    zone = _crosswalk(snapshot, crosswalk_id)['zone']
    result = dict(parameters)
    result['occupied_zones'] = [*result.get('occupied_zones', []), zone]
    return result
