from pathlib import Path
import json
import subprocess

from ament_index_python.packages import get_package_prefix, get_package_share_path
import pytest

from uamc_sim import roundabout_scenarios, truth_config
from uamc_sim.course_world import export_snapshot, load_manifest, task_start


@pytest.fixture(scope='module')
def snapshot():
    data = get_package_share_path('uamc_course') / 'data'
    manifest = load_manifest('intermediate')
    return export_snapshot(data / manifest['course']['graph'], data / manifest['course']['overlay'],
                           Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'))


def test_exits_are_ordered_along_the_ring_from_the_entry(snapshot):
    exits = roundabout_scenarios.ring_exits(snapshot, 'rb1_entry_318')
    assert [port['id'] for port in exits] == ['rb1_exit_405', 'rb1_exit_397', 'rb1_exit_367', 'rb1_exit_332']
    assert [port['edge'] for port in exits] == [1439, 1430, 1400, 1361]


def test_each_case_routes_to_its_assigned_exit_without_mutating_the_base(snapshot):
    manifest = load_manifest('intermediate')
    before = json.dumps(manifest, sort_keys=True)
    ends = {}
    for case in roundabout_scenarios.CASES:
        routed = roundabout_scenarios.manifest_for_case(manifest, snapshot, case)
        assert routed['start'] == 'start_ring_318'
        assert routed['route']['via'] == ['318']
        ends[case] = routed['route']['to']
    assert ends == {'empty': '405', 'wait': '405', 'exit1': '405', 'exit2': '397', 'exit3': '367'}
    assert json.dumps(manifest, sort_keys=True) == before


def test_the_manifest_names_the_snapshots_ring_zone_and_the_task_start(snapshot):
    config = load_manifest('intermediate')['roundabout']
    ring, = snapshot['roundabouts']
    assert config['ring_zone'] == ring['ring_zone']
    assert task_start(load_manifest('intermediate'), 'roundabout') in {start['id'] for start in snapshot['starts']}
    assert config['entry'] in {entry['id'] for entry in ring['entries']}


def test_only_the_wait_case_schedules_the_ring_zone():
    manifest = load_manifest('intermediate')
    wait = roundabout_scenarios.observer_for_case(truth_config.parameters(), manifest, 'wait')
    assert wait['occupied_until_zones'] == ['z_rb1_ring'] and wait['occupied_until_s'] > 0
    for case in ('empty', 'exit1', 'exit2', 'exit3'):
        observer = roundabout_scenarios.observer_for_case(truth_config.parameters(), manifest, case)
        assert 'occupied_until_zones' not in observer and 'occupied_zones' not in observer
    with pytest.raises(ValueError):
        roundabout_scenarios.observer_for_case({}, manifest, 'nope')
