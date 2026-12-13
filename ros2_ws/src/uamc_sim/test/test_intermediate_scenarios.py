"""The T12 Intermediate cases: one run on the connected route with every event set by the case."""
from pathlib import Path
import json

from ament_index_python.packages import get_package_prefix, get_package_share_path
import pytest

from uamc_sim import intermediate_scenarios, parking_scenarios, truth_config
from uamc_sim.course_world import export_snapshot, load_manifest


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    manifest = load_manifest('intermediate')
    return export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                           Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))


def test_every_case_drives_the_connected_route_from_its_start(snapshot):
    manifest = load_manifest('intermediate')
    before = json.dumps(manifest, sort_keys=True)
    for case in intermediate_scenarios.CASES:
        routed = intermediate_scenarios.manifest_for_case(manifest, snapshot, case)
        assert routed['start'] == 'start_route'
        assert (routed['route']['via'], routed['route']['to']) == (['318', '333'], '227')
    assert json.dumps(manifest, sort_keys=True) == before


def test_the_light_is_green_when_reached_except_in_the_red_to_green_case(snapshot):
    manifest = load_manifest('intermediate')
    for case in ('nominal', 'crosswalk'):
        phases = intermediate_scenarios.manifest_for_case(manifest, snapshot, case)['signals']['tl_junction']['phases']
        assert [phase['state'] for phase in phases] == ['green']
    phases = intermediate_scenarios.manifest_for_case(manifest, snapshot, 'red_green')['signals']['tl_junction']['phases']
    assert [phase['state'] for phase in phases] == ['red', 'green']


def test_the_bay_is_free_between_two_parked_cars_in_every_case(snapshot):
    manifest = load_manifest('intermediate')
    free = parking_scenarios.manifest_for_case(manifest, snapshot, 'free')['parked_cars']
    for case in intermediate_scenarios.CASES:
        assert intermediate_scenarios.manifest_for_case(manifest, snapshot, case)['parked_cars'] == free
        observer = intermediate_scenarios.observer_for_case(truth_config.parameters(), manifest, snapshot, case)
        assert observer['occupied_bays'] == manifest['parking']['neighbours']
        assert 'unknown_bays' not in observer


def test_only_the_crosswalk_case_has_someone_on_a_crosswalk_and_they_leave(snapshot):
    manifest = load_manifest('intermediate')
    config = manifest['intermediate']
    zone = next(cw['zone'] for cw in snapshot['crosswalks'] if cw['id'] == config['crosswalk'])
    observer = intermediate_scenarios.observer_for_case(truth_config.parameters(), manifest, snapshot, 'crosswalk')
    assert observer['occupied_until_zones'] == [zone] == ['z_cw_junction_south']
    assert observer['occupied_until_s'] == config['crosswalk_clear_s'] > 0
    for case in ('nominal', 'red_green'):
        observer = intermediate_scenarios.observer_for_case(truth_config.parameters(), manifest, snapshot, case)
        assert 'occupied_until_zones' not in observer and 'occupied_zones' not in observer


def test_unknown_cases_are_refused(snapshot):
    manifest = load_manifest('intermediate')
    with pytest.raises(ValueError):
        intermediate_scenarios.manifest_for_case(manifest, snapshot, 'green')
    with pytest.raises(ValueError):
        intermediate_scenarios.observer_for_case({}, manifest, snapshot, 'green')
