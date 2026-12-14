"""Sim-only Intermediate run scenarios (T12), recorded in the course session.

One run on the connected route (the manifest's start and route): the crosswalks, the signal, the
roundabout and the parking bay, each set by the case through the owners of its own scenarios
(`signal_scenarios`, `parking_scenarios`) and the truth observer:

- `nominal`: the light is green when reached, the ring and every crosswalk are clear, and the bay is
  free between two parked cars;
- every case also has the static obstruction (REQ-ROUTE-05): a post on the bottom road's straight
  stretch (manifest `intermediate.obstruction`), which the car holds short of and passes;
- `crosswalk`: as nominal, but someone is on the manifest's crosswalk until a sim time (a
  pedestrian who crosses and leaves), so the car holds outside it and then goes;
- `kerb_pedestrian`: a static doll waits at the kerb; the zone clears on the crosswalk schedule.
- `red_green`: as nominal, but the light is red when reached and turns green;
- `bypass_blocked`: as nominal, but a box stands on the lane where the bypass returns (manifest
  `intermediate.return_blocker`). The bypass is refused with its reason, and the probe stops the run (B7);
- `lane_dropout`: as nominal; the probe freezes the lane camera's node for 3 s on the road to the
  ring, so the course reference steers with its reason, and the lane steers again after (B8).
"""
from copy import deepcopy

from uamc_sim import parking_scenarios, pedestrian_scenarios, signal_scenarios

CASES = ('nominal', 'crosswalk', 'red_green', 'bypass_blocked', 'lane_dropout', 'kerb_pedestrian')


def _check(case):
    if case not in CASES:
        raise ValueError(f'unknown intermediate scenario {case!r}')


def manifest_for_case(manifest, snapshot, case):
    """A copy of the manifest with the case's light timing and the parked cars of a free bay; the
    start and route stay the manifest's own (the connected Intermediate route)."""
    _check(case)
    result = signal_scenarios.manifest_for_case(manifest, 'red_green' if case == 'red_green' else 'green')
    parked = parking_scenarios.manifest_for_case(manifest, snapshot, 'free')
    result['parked_cars'] = deepcopy(parked['parked_cars'])
    obstruction = manifest['intermediate']['obstruction']
    result['route_obstacles'] = [{key: deepcopy(obstruction[key]) for key in ('name', 'pose', 'size_m')}]
    if case == 'bypass_blocked':
        blocker = manifest['intermediate']['return_blocker']
        result['route_obstacles'].append({key: deepcopy(blocker[key]) for key in ('name', 'pose', 'size_m')})
    if case == 'kerb_pedestrian':
        result = pedestrian_scenarios.manifest_with_pedestrian(
            result, snapshot, manifest['intermediate']['crosswalk'],
            left_m=manifest['intermediate']['kerb_pedestrian']['left_m'])
    return result


def observer_for_case(parameters, manifest, snapshot, case):
    """The truth observer's parameters for the case: the free bay's parked neighbours, and in the
    `crosswalk` case the crosswalk's zone occupied until `crosswalk_clear_s` of sim time."""
    _check(case)
    result = parking_scenarios.observer_for_case(parameters, manifest, 'free')
    if case in ('crosswalk', 'kerb_pedestrian'):
        config = manifest['intermediate']
        zone = next(cw['zone'] for cw in snapshot['crosswalks'] if cw['id'] == config['crosswalk'])
        result['occupied_until_zones'] = [zone]
        result['occupied_until_s'] = float(config['crosswalk_clear_s'])
    return result
