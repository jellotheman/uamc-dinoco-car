"""Sim-only signal-junction scenarios, recorded in the course session."""
from copy import deepcopy

CASES = ('normal', 'green', 'red', 'yellow', 'unknown', 'stale', 'blocked', 'red_green')


def manifest_for_case(manifest, case):
    if case not in CASES:
        raise ValueError(f'unknown signal scenario {case!r}')
    result = deepcopy(manifest)
    if case == 'normal':
        return result
    colour = case if case in ('red', 'yellow') else 'green'
    phases = [{'state': colour, 'duration_s': 1000.0}]
    if case == 'red_green':
        # Red for 12 s of sim time: the car holds at the light from about 2.4 s (signal task) and
        # within a few seconds on the Intermediate route (the light is 1.4 m along it), so it
        # still arrives on red and holds well past the 0.45 s standstill dwell. Was 30 s.
        phases = [{'state': 'red', 'duration_s': 12.0},
                  {'state': 'green', 'duration_s': 1000.0}]
    result['signals']['tl_junction']['phases'] = phases
    result['signals']['tl_junction']['repeat'] = False
    return result


def observer_for_case(parameters, case):
    if case not in CASES:
        raise ValueError(f'unknown signal scenario {case!r}')
    result = dict(parameters)
    if case == 'blocked':
        result['occupied_zones'] = ['z_junction_north_exit']
    if case in ('unknown', 'stale'):
        result['signal_observation_mode'] = case
    return result
