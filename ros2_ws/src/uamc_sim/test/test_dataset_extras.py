"""Extra signs and backdrop choices of the dataset generator (T8d)."""
import math

import pytest

from uamc_sim import dataset_generator

ALL_NINE = ['stop', 'parking', 'priority', 'crosswalk', 'highway_entrance', 'highway_exit',
            'roundabout', 'one_way', 'no_entry']


def index():
    return {'traffic_side': 'keep_left', 'signs': {
        'a': {'type': 'stop', 'x': 0.0, 'y': 0.3, 'yaw': 0.0},
        'b': {'type': 'roundabout', 'x': 5.0, 'y': 1.0, 'yaw': math.pi / 2},
        'c': {'type': 'parking', 'x': 9.0, 'y': 0.3, 'yaw': 0.0}}}


def test_extras_are_exactly_the_sign_types_the_scene_does_not_place():
    extras = dataset_generator.extra_signs(index(), ALL_NINE)
    assert {s['type'] for s in extras.values()} == set(ALL_NINE) - {'stop', 'roundabout', 'parking'}
    assert len(extras) == 6 and all(s['extra'] for s in extras.values())


def test_extras_never_stand_on_top_of_each_other_or_a_real_sign():
    extras = dataset_generator.extra_signs(index(), ALL_NINE)
    points = [(s['x'], s['y']) for s in [*extras.values(), *index()['signs'].values()]]
    for i, p in enumerate(points):
        for q in points[i + 1:]:
            assert math.dist(p, q) >= 0.4


def test_extras_keep_the_anchor_facing_and_stand_outside_the_lane():
    extras = dataset_generator.extra_signs(index(), ['priority'])
    extra = extras['extra_priority']
    anchor = index()['signs']['a']
    assert extra['yaw'] == anchor['yaw'] and extra['y'] > anchor['y']   # keep-left: outward is +y at yaw 0


def test_no_extras_when_the_scene_places_every_requested_type():
    assert dataset_generator.extra_signs(index(), ['stop', 'parking']) == {}


def test_sign_classes_come_from_the_detector_class_list():
    classes = dataset_generator.sign_classes(
        ['stop', 'parking', 'traffic_light', 'pedestrian'])
    assert classes == ['stop', 'parking']
    with pytest.raises(ValueError):
        dataset_generator.sign_classes(['stop'])
