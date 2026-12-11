"""The route parameters every course node takes come from one place (T8f-a)."""
import pytest
from ament_index_python.packages import get_package_share_path

from uamc_sim import course_route
from uamc_sim.course_world import load_manifest

COURSE_SHARE = get_package_share_path('uamc_course')


def test_reference_config_is_the_installed_file():
    config = course_route.reference_config(COURSE_SHARE)
    assert config == {'min_radius_m': 0.411, 'spacing_m': 0.05}


def test_route_parameters_hold_everything_a_node_declares(tmp_path):
    manifest = load_manifest('intermediate')
    parameters = course_route.route_parameters(manifest, COURSE_SHARE)
    assert set(parameters) == {
        'graph_file', 'overlay_file', 'route_start_id', 'route_via', 'route_to',
        'route_min_radius_m', 'route_spacing_m'}
    assert parameters['route_start_id'] == manifest['start']
    assert parameters['route_min_radius_m'] == 0.411
    declared = course_route.route_parameters(manifest, COURSE_SHARE, route=('s', ['a'], 'z'))
    assert (declared['route_start_id'], declared['route_via'], declared['route_to']) == ('s', ['a'], 'z')


@pytest.mark.parametrize('text', ['min_radius_m: 0\nspacing_m: 0.05\n', 'min_radius_m: 0.4\n', '[]'])
def test_a_bad_reference_config_is_refused(tmp_path, text):
    (tmp_path / 'config').mkdir()
    (tmp_path / 'config/reference.yaml').write_text(text)
    with pytest.raises(ValueError):
        course_route.reference_config(tmp_path)

