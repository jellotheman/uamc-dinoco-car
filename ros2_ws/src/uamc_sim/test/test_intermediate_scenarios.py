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


def test_the_lane_dropout_case_is_the_nominal_scene(snapshot):
    manifest = load_manifest('intermediate')
    assert 'lane_dropout' in intermediate_scenarios.CASES
    assert (intermediate_scenarios.manifest_for_case(manifest, snapshot, 'lane_dropout')
            == intermediate_scenarios.manifest_for_case(manifest, snapshot, 'nominal'))
    parameters = {'seed': 1}
    assert (intermediate_scenarios.observer_for_case(parameters, manifest, snapshot, 'lane_dropout')
            == intermediate_scenarios.observer_for_case(parameters, manifest, snapshot, 'nominal'))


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


def test_every_case_has_the_static_obstruction_on_the_straight_stretch_off_the_bay_cars(snapshot):
    manifest = load_manifest('intermediate')
    config = manifest['intermediate']['obstruction']
    zone = next(z for z in snapshot['zones'] if z['id'] == config['stretch'])
    assert zone['kind'] == 'bypass_stretch'
    nodes = {str(n['id']): n for n in snapshot['nodes']}
    edges = {e['id']: e for e in snapshot['edges']}
    # The post stands within the stretch's x range, inside the lane's swept corridor (a car half width
    # 0.125 m) on the side opposite the oncoming one, and clear of the parked cars.
    x0, x1 = (nodes[str(edges[zone['edges'][i]][end])]['x'] for i, end in ((0, 'from'), (-1, 'to')))
    assert x1 + 0.5 < config['pose'][0] < x0 - 1.0
    lane_y = nodes[str(edges[zone['edges'][2]]['from'])]['y']
    assert 0.0 < lane_y - config['pose'][1] < 0.125
    for case in intermediate_scenarios.CASES:
        routed = intermediate_scenarios.manifest_for_case(manifest, snapshot, case)
        assert routed['route_obstacles'][0] == {key: config[key] for key in ('name', 'pose', 'size_m')}
        for car in routed['parked_cars']:
            assert abs(car['pose'][0] - config['pose'][0]) > 1.0
    assert 'route_obstacles' not in manifest


def test_only_the_blocked_case_has_a_box_on_the_lane_where_the_bypass_returns(snapshot):
    manifest = load_manifest('intermediate')
    post, blocker = manifest['intermediate']['obstruction'], manifest['intermediate']['return_blocker']
    zone = next(z for z in snapshot['zones'] if z['id'] == post['stretch'])
    nodes = {str(n['id']): n for n in snapshot['nodes']}
    edges = {e['id']: e for e in snapshot['edges']}
    x1 = nodes[str(edges[zone['edges'][-1]]['to'])]['x']
    lane_y = nodes[str(edges[zone['edges'][2]]['from'])]['y']
    # The car drives -x here. The departure is about 0.80 m before the post; the bypass returns to the
    # lane between 1.52 m and 2.55 m from it, so 0.72 m to 1.75 m past the post, inside the stretch.
    assert x1 < blocker['pose'][0]
    assert 0.72 < post['pose'][0] - blocker['pose'][0] < 1.75
    assert abs(blocker['pose'][1] - lane_y) < 0.01
    routed = intermediate_scenarios.manifest_for_case(manifest, snapshot, 'bypass_blocked')
    assert routed['route_obstacles'][1] == {key: blocker[key] for key in ('name', 'pose', 'size_m')}
    for case in ('nominal', 'crosswalk', 'red_green'):
        assert len(intermediate_scenarios.manifest_for_case(manifest, snapshot, case)['route_obstacles']) == 1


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


def test_the_signal_head_is_in_lamp_range_from_the_hold_short_of_the_crosswalk(snapshot, tmp_path):
    """T12 rules: the signal holds short of cw_junction_south, and the lit lamp must still be seen.

    The car's front holds the mission's route margin (0.15 m) and stop target (0.22 m) short of
    the crosswalk's near edge; the camera is footprint_front - camera_x (0.07 m) behind the front.
    """
    import math
    from pathlib import Path as P
    from uamc_sim import course_world
    sim = P(__file__).resolve().parents[1]
    index = course_world.write_course_world(
        sim / 'worlds/practice_base.sdf', tmp_path / 'world.sdf', snapshot,
        load_manifest('intermediate'), sim / 'textures')
    near = next(m for m in snapshot['landmarks'] if m['id'] == 'cw_junction_south')
    line = next(m for m in snapshot['landmarks'] if m['id'] == 'sl_junction_south')
    head = index['signals']['tl_junction']
    back = 0.15 + 0.22 + 0.07
    camera = (near['x'] - back * math.cos(line['yaw_rad']), near['y'] - back * math.sin(line['yaw_rad']))
    assert math.hypot(head['x'] - camera[0], head['y'] - camera[1]) <= truth_config.parameters()['signal_range_m'] - 0.1


def test_kerb_pedestrian_has_a_doll_and_the_crosswalk_occupancy(snapshot):
    manifest = load_manifest('intermediate')
    assert 'kerb_pedestrian' in intermediate_scenarios.CASES
    routed = intermediate_scenarios.manifest_for_case(manifest, snapshot, 'kerb_pedestrian')
    doll, = routed['pedestrians']
    assert doll['pose'][0] == pytest.approx(15.04, abs=0.002)
    assert doll['pose'][1] == pytest.approx(2.715, abs=0.002)
    nominal = intermediate_scenarios.manifest_for_case(manifest, snapshot, 'nominal')
    assert routed['parked_cars'] == nominal['parked_cars']
    assert routed['route_obstacles'] == nominal['route_obstacles']
    assert intermediate_scenarios.observer_for_case({}, manifest, snapshot, 'kerb_pedestrian') == intermediate_scenarios.observer_for_case({}, manifest, snapshot, 'crosswalk')
