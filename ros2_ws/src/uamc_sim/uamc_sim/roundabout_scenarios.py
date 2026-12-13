"""Sim-only roundabout scenarios, recorded in the course session.

The route of each case is computed from the course snapshot: the exits of the entry's roundabout
are ordered along the ring's travel direction starting at the entry, so "first, second and third
exit" are the first, second and third exit edges the car meets on the ring.
"""
from copy import deepcopy

from uamc_sim.course_world import task_start

CASES = ('empty', 'wait', 'exit1', 'exit2', 'exit3')
EXIT_OF_CASE = {'empty': 1, 'wait': 1, 'exit1': 1, 'exit2': 2, 'exit3': 3}


def _roundabout_of(snapshot, entry_id):
    for roundabout in snapshot['roundabouts']:
        for entry in roundabout['entries']:
            if entry['id'] == entry_id:
                return roundabout, entry
    raise ValueError(f'unknown roundabout entry {entry_id!r}')


def ring_exits(snapshot, entry_id):
    """The exit ports of the entry's roundabout in the order the car meets them on the ring: each
    port with the node it leaves the ring at (`ring_node`) and the node it ends at (`end_node`)."""
    roundabout, entry = _roundabout_of(snapshot, entry_id)
    edges = {edge['id']: edge for edge in snapshot['edges']}
    ring = {edges[edge_id]['from']: edges[edge_id] for edge_id in roundabout['ring_edges']}
    node = edges[entry['edge']]['to']
    exits_at = {edges[port['edge']]['from']: port for port in roundabout['exits']}
    ordered, seen = [], set()
    while node not in seen:
        seen.add(node)
        if node in exits_at:
            port = exits_at[node]
            ordered.append({'id': port['id'], 'edge': port['edge'], 'ring_node': node,
                            'end_node': edges[port['edge']]['to']})
        if node not in ring:
            break
        node = ring[node]['to']
    return ordered


def exit_for_case(snapshot, entry_id, case):
    """The exit port the case assigns."""
    if case not in CASES:
        raise ValueError(f'unknown roundabout scenario {case!r}')
    exits = ring_exits(snapshot, entry_id)
    index = EXIT_OF_CASE[case]
    if index > len(exits):
        raise ValueError(f'{entry_id} has no exit number {index}')
    return exits[index - 1]


def manifest_for_case(manifest, snapshot, case):
    """A copy of the manifest whose start and route are the case's: from the roundabout task's
    start through the entry's road to the assigned exit's end node."""
    config = manifest['roundabout']
    port = exit_for_case(snapshot, config['entry'], case)
    edges = {edge['id']: edge for edge in snapshot['edges']}
    _, entry = _roundabout_of(snapshot, config['entry'])
    result = deepcopy(manifest)
    result['start'] = task_start(manifest, 'roundabout')
    result['route'] = {'via': [edges[entry['edge']]['from']], 'to': port['end_node']}
    return result


def observer_for_case(parameters, manifest, case):
    if case not in CASES:
        raise ValueError(f'unknown roundabout scenario {case!r}')
    result = dict(parameters)
    if case == 'wait':
        config = manifest['roundabout']
        result['occupied_until_zones'] = [config['ring_zone']]
        result['occupied_until_s'] = float(config['wait_until_s'])
    return result
