"""Real practice-overlay routes for scorer tests: the task routes and the two-pass fixtures."""
import json
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_path

from uamc_sim.course_world import export_snapshot

SIGNAL_TWICE = ('start_route', ['318', '333', '261'], '330')
RING_TWICE = ('start_ring_318', ['318', '333', '321'], '405')
VIA_342 = ('start_route', ['342'], '405')
_SETUP = json.loads((Path(__file__).parent / 'data' / 'course_task_setup.json').read_text())
# The distinct task routes, keyed as in the B6 plan.
REAL_ROUTES = {
    'signal_junction': ('start_route', ['56'], '330'),
    'roundabout_405': ('start_ring_318', ['318'], '405'),
    'roundabout_397': ('start_ring_318', ['318'], '397'),
    'roundabout_367': ('start_ring_318', ['318'], '367'),
    'parking': ('start_bays', ['230'], '226'),
    'intermediate': ('start_route', ['318', '333'], '227'),
}


def setup_routes():
    """The distinct routes course_task_setup.json holds, as (start, via, to)."""
    return {(r['route']['start'], tuple(r['route']['via']), r['route']['to'])
            for r in _SETUP.values() if 'route' in r}


def route_snapshot(route, min_radius_m=0.411):
    data = get_package_share_path('uamc_course') / 'data'
    return export_snapshot(data / 'Competition_track_graph.graphml',
                           data / 'practice_intermediate_section_overlay.yaml',
                           Path(get_package_prefix('uamc_course'), 'lib/uamc_course/course_export'),
                           route=route, reference={'min_radius_m': min_radius_m, 'spacing_m': 0.05})
