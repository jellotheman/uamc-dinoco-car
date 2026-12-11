"""Dataset tools (T8c): session environments and splits, camera effects, the writer's formats."""
import json
import math
import random

import numpy as np
import pytest

from uamc_sim import camera_effects, dataset_session
from uamc_sim.dataset_labels import Label
from uamc_sim.dataset_writer import DatasetWriter, OBJECT_COLUMNS

CLASSES = ['stop', 'parking', 'priority', 'crosswalk', 'highway_entrance', 'highway_exit',
           'roundabout', 'one_way', 'no_entry', 'traffic_light', 'pedestrian', 'obstacle_car']


# ---- sessions and splits ----
def test_sun_direction_is_a_unit_vector_pointing_down_from_the_sun():
    for azimuth, elevation in ((0.0, 0.5), (2.0, 1.2), (-1.0, 0.3)):
        d = dataset_session.sun_direction(azimuth, elevation)
        assert math.sqrt(sum(c * c for c in d)) == pytest.approx(1.0)
        assert d[2] < 0
    # Sun due east (azimuth 0) and 45 degrees up: the light travels west and down.
    d = dataset_session.sun_direction(0.0, math.pi / 4)
    assert d[0] == pytest.approx(-math.sqrt(0.5)) and d[1] == pytest.approx(0.0, abs=1e-12)
    assert d[2] == pytest.approx(-math.sqrt(0.5))


def test_environments_are_reproducible_and_differ_between_sessions():
    a = dataset_session.draw_environment(random.Random(5))
    b = dataset_session.draw_environment(random.Random(5))
    c = dataset_session.draw_environment(random.Random(6))
    assert a == b and a != c


def test_environments_stay_inside_the_documented_ranges():
    rng = random.Random(1)
    for _ in range(200):
        env = dataset_session.draw_environment(rng)
        assert 0.15 <= env.sun_elevation_rad <= 1.4
        assert 0.15 <= env.sun_intensity <= 1.2
        assert 0.0 <= env.fill_intensity <= 0.7
        assert -1.0 <= env.exposure_ev <= 1.0
        assert 0.0 <= env.bloom <= 0.6
        assert 0.0 <= env.noise_sigma <= 6.0
        assert len(env.sun_tint) == 3 and all(0.8 <= c <= 1.0 for c in env.sun_tint)


def test_splits_are_by_whole_sessions_and_every_split_is_present():
    for n in (3, 5, 10, 20):
        splits = dataset_session.assign_splits(n)
        assert len(splits) == n
        assert set(splits) == {'train', 'val', 'holdout'}
        assert splits.count('train') > splits.count('holdout') >= 1 or n < 5
    with pytest.raises(ValueError):
        dataset_session.assign_splits(2)


def test_lamp_states_cycle_so_each_is_equally_often_shown():
    states = dataset_session.lamp_state_plan(random.Random(2), 9)
    assert sorted(states) == ['green'] * 3 + ['red'] * 3 + ['yellow'] * 3
    assert len(dataset_session.lamp_state_plan(random.Random(2), 4)) == 4


# ---- camera effects ----
def effects(**kwargs):
    base = {'exposure_ev': 0.0, 'bloom': 0.0, 'noise_sigma': 0.0}
    base.update(kwargs)
    return camera_effects.Effects(**base)


def test_neutral_effects_leave_the_frame_alone():
    image = np.random.default_rng(0).integers(0, 255, (24, 32, 3), dtype=np.uint8)
    out = camera_effects.apply_effects(image, effects(), np.random.default_rng(0))
    assert np.array_equal(out, image)


def test_one_stop_of_exposure_doubles_a_dark_frame_and_saturates_a_bright_one():
    image = np.full((8, 8, 3), 60, dtype=np.uint8)
    brighter = camera_effects.apply_effects(image, effects(exposure_ev=1.0), np.random.default_rng(0))
    assert np.all(brighter == 120)
    darker = camera_effects.apply_effects(image, effects(exposure_ev=-1.0), np.random.default_rng(0))
    assert np.all(darker == 30)
    white = np.full((8, 8, 3), 200, dtype=np.uint8)
    assert np.all(camera_effects.apply_effects(white, effects(exposure_ev=1.0), np.random.default_rng(0)) == 255)


def test_bloom_spreads_a_bright_spot_into_its_dark_neighbourhood_and_leaves_dark_frames_alone():
    image = np.zeros((41, 41, 3), dtype=np.uint8)
    image[17:24, 17:24] = (255, 255, 255)
    out = camera_effects.apply_effects(image, effects(bloom=0.5), np.random.default_rng(0))
    assert out[20, 27].min() > 0 and out[20, 20].min() >= 250
    assert np.array_equal(camera_effects.apply_effects(image, effects(), np.random.default_rng(0)), image)
    dark = np.full((16, 16, 3), 40, dtype=np.uint8)
    assert np.array_equal(camera_effects.apply_effects(dark, effects(bloom=0.5), np.random.default_rng(0)), dark)


def test_noise_follows_the_seed_and_has_the_stated_spread():
    image = np.full((64, 64, 3), 128, dtype=np.uint8)
    a = camera_effects.apply_effects(image, effects(noise_sigma=4.0), np.random.default_rng(3))
    b = camera_effects.apply_effects(image, effects(noise_sigma=4.0), np.random.default_rng(3))
    assert np.array_equal(a, b)
    assert a.astype(float).std() == pytest.approx(4.0, abs=0.5)


# ---- writer ----
def label(class_name='stop', box=(100.0, 50.0, 140.0, 90.0), range_m=1.0, state=None):
    return Label('sign_x', class_name, box, range_m, 0.1, 1.0, state)


def test_writer_writes_yolo_coco_and_truth_rows_with_the_class_list_order(tmp_path):
    writer = DatasetWriter(tmp_path, CLASSES, width=640, height=480)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    writer.add_frame('train', 's00', 's00_000001', image, [label(), label('traffic_light', (200, 100, 230, 220), 1.4, 'red')],
                     view_distance_m=1.0)
    writer.add_frame('holdout', 's02', 's02_000001', image, [], view_distance_m=None)
    writer.finish(camera={'k': []}, sessions={'s00': {'split': 'train'}})

    yolo = (tmp_path / 'labels/train/s00_000001.txt').read_text().splitlines()
    assert yolo[0].split()[0] == '0'                    # stop is line 1 of the class list: index 0
    assert [float(v) for v in yolo[0].split()[1:]] == pytest.approx([120 / 640, 70 / 480, 40 / 640, 40 / 480], abs=1e-5)
    assert yolo[1].split()[0] == '9'                    # traffic_light
    assert (tmp_path / 'labels/holdout/s02_000001.txt').read_text() == ''   # a background frame
    assert (tmp_path / 'images/train/s00_000001.jpg').is_file()

    coco = json.loads((tmp_path / 'annotations/instances_train.json').read_text())
    assert [c['id'] for c in coco['categories']] == list(range(len(CLASSES)))
    assert [c['name'] for c in coco['categories']] == CLASSES
    assert coco['images'][0]['file_name'] == 's00_000001.jpg' and coco['images'][0]['width'] == 640
    assert coco['annotations'][0]['bbox'] == [100.0, 50.0, 40.0, 40.0]   # x, y, width, height
    assert coco['annotations'][0]['area'] == 1600.0 and coco['annotations'][0]['category_id'] == 0
    assert json.loads((tmp_path / 'annotations/instances_holdout.json').read_text())['annotations'] == []

    rows = [line.split('\t') for line in (tmp_path / 'objects.tsv').read_text().splitlines()]
    assert rows[0] == OBJECT_COLUMNS
    by_class = {r[OBJECT_COLUMNS.index('class')]: r for r in rows[1:]}
    light = by_class['traffic_light']
    assert light[OBJECT_COLUMNS.index('lamp_state')] == 'red'
    assert float(light[OBJECT_COLUMNS.index('range_m')]) == pytest.approx(1.4)
    assert light[OBJECT_COLUMNS.index('split')] == 'train'
    background = by_class['-']
    assert background[OBJECT_COLUMNS.index('frame')] == 's02_000001'
    assert (tmp_path / 'classes.txt').read_text().split() == CLASSES
    assert json.loads((tmp_path / 'sessions.json').read_text()) == {'s00': {'split': 'train'}}


def test_writer_refuses_a_class_that_is_not_in_the_class_list(tmp_path):
    writer = DatasetWriter(tmp_path, CLASSES, width=64, height=48)
    with pytest.raises(ValueError, match='not in the class list'):
        writer.add_frame('train', 's0', 'f', np.zeros((48, 64, 3), np.uint8), [label('yield')], view_distance_m=1.0)
