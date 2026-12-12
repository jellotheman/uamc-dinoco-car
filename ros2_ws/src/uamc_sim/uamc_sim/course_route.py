"""The route parameters every course node takes, built in one place (T8f-a, audit finding 3).

The launches (the practice session, the localize check, the standalone simulator) and the sim
world writer ask here for the graph and overlay files, the route and the reference path's
minimum radius and spacing (`uamc_course/config/reference.yaml`), so no node plans its route
from a default of its own and every `route_s` is on the same arc length.
"""

from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_path


def reference_config(course_share=None):
    """{'min_radius_m', 'spacing_m'} from uamc_course's config/reference.yaml."""
    share = Path(course_share) if course_share else get_package_share_path('uamc_course')
    config = yaml.safe_load((share / 'config/reference.yaml').read_text())
    for key in ('min_radius_m', 'spacing_m'):
        value = config.get(key) if isinstance(config, dict) else None
        if type(value) not in (int, float) or not value > 0:
            raise ValueError(f'uamc_course reference.yaml: {key} must be a positive number')
    return {'min_radius_m': float(config['min_radius_m']), 'spacing_m': float(config['spacing_m'])}


def route_parameters(manifest, course_share=None, route=None):
    """The node parameters of the named course scene's route: `graph_file`, `overlay_file`,
    `route_start_id`, `route_via`, `route_to`, `route_min_radius_m` and `route_spacing_m`.
    `route` is (start id, via, to) when the session declares its own (it equals the manifest's)."""
    share = Path(course_share) if course_share else get_package_share_path('uamc_course')
    start, via, to = route if route is not None else (
        manifest['start'], manifest['route']['via'], manifest['route']['to'])
    reference = reference_config(share)
    return {
        'graph_file': str(share / 'data' / manifest['course']['graph']),
        'overlay_file': str(share / 'data' / manifest['course']['overlay']),
        'route_start_id': start, 'route_via': list(via), 'route_to': to,
        'route_min_radius_m': reference['min_radius_m'], 'route_spacing_m': reference['spacing_m'],
    }
