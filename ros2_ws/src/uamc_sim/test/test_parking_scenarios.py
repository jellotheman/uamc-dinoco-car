from pathlib import Path
import json
import math

from ament_index_python.packages import get_package_prefix, get_package_share_path
import pytest

from uamc_sim import parking_scenarios, truth_config
from uamc_sim.course_world import export_snapshot, load_manifest, task_start


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    manifest = load_manifest('intermediate')
    return export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                           Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))


def test_the_manifest_names_bays_and_a_start_the_snapshot_has(snapshot):
    config = load_manifest('intermediate')['parking']
    bays = {bay['id']: bay for bay in snapshot['parking_bays']}
    assert config['bay'] in bays and bays[config['bay']]['entry'] != 'forward'
    assert set(config['neighbours']) <= set(bays) - {config['bay']}
    assert task_start(load_manifest('intermediate'), 'parking') in {start['id'] for start in snapshot['starts']}


def test_the_assigned_bay_lies_between_its_two_neighbours_on_the_road(snapshot):
    config = load_manifest('intermediate')['parking']
    bays = {bay['id']: bay for bay in snapshot['parking_bays']}
    xs = sorted(bays[name]['x'] for name in (*config['neighbours'], config['bay']))
    assert xs[1] == bays[config['bay']]['x']
    assert abs(bays[config['neighbours'][0]]['y'] - bays[config['bay']]['y']) < 1e-6
    assert abs(bays[config['neighbours'][1]]['y'] - bays[config['bay']]['y']) < 1e-6


def test_every_case_starts_at_the_task_start_and_routes_past_the_bay(snapshot):
    manifest = load_manifest('intermediate')
    before = json.dumps(manifest, sort_keys=True)
    for case in parking_scenarios.CASES:
        routed = parking_scenarios.manifest_for_case(manifest, snapshot, case)
        assert routed['start'] == task_start(manifest, 'parking') == 'start_bays'
        assert routed['route'] == {'via': manifest['parking']['route_via'], 'to': manifest['parking']['route_to']}
    assert json.dumps(manifest, sort_keys=True) == before


def test_neighbours_are_parked_in_every_case_and_the_bay_only_when_occupied(snapshot):
    manifest = load_manifest('intermediate')
    config = manifest['parking']
    bays = {bay['id']: bay for bay in snapshot['parking_bays']}
    names = {}
    for case in parking_scenarios.CASES:
        cars = parking_scenarios.manifest_for_case(manifest, snapshot, case)['parked_cars']
        names[case] = {car['name'] for car in cars}
        for car in cars:
            bay = bays[car['name'].removeprefix('parked_')]
            # Centred in the assigned bay, toward the far end of a neighbour's (along the road).
            shift = 0.0 if bay['id'] == config['bay'] else config['car_offset_m']
            assert abs(math.dist(car['pose'][:2], [bay['x'], bay['y']]) - shift) < 1e-6
            assert car['pose'][1] == pytest.approx(bay['y'], abs=1e-6)
            if shift:
                assert abs(car['pose'][0] - bays[config['bay']]['x']) > abs(bay['x'] - bays[config['bay']]['x'])
            # Inside the painted bay, with room to spare on every side.
            assert car['size_m'][0] < bay['length_m'] and car['size_m'][1] < bay['width_m']
    neighbours = {f'parked_{name}' for name in config['neighbours']}
    assert names['free'] == names['uncertain'] == neighbours
    assert names['occupied'] == neighbours | {f"parked_{config['bay']}"}
    assert 'parked_cars' not in manifest


def test_the_observer_is_told_which_bays_are_taken_and_which_it_cannot_tell(snapshot):
    manifest = load_manifest('intermediate')
    config = manifest['parking']
    base = truth_config.parameters()
    free = parking_scenarios.observer_for_case(base, manifest, 'free')
    assert free['occupied_bays'] == config['neighbours'] and 'unknown_bays' not in free
    occupied = parking_scenarios.observer_for_case(base, manifest, 'occupied')
    assert set(occupied['occupied_bays']) == {*config['neighbours'], config['bay']}
    uncertain = parking_scenarios.observer_for_case(base, manifest, 'uncertain')
    assert uncertain['unknown_bays'] == [config['bay']]
    assert uncertain['occupied_bays'] == config['neighbours']
    with pytest.raises(ValueError):
        parking_scenarios.observer_for_case(base, manifest, 'nope')
    with pytest.raises(ValueError):
        parking_scenarios.manifest_for_case(manifest, snapshot, 'nope')
