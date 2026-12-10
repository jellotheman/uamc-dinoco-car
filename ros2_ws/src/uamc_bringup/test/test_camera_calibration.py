"""camera_info YAML files and the profile's check of the calibration it names."""

from copy import deepcopy
import math
from pathlib import Path

import pytest
import yaml

from uamc_bringup.camera_calibration import read_camera_info, write_camera_info
from uamc_bringup.physical_profile import (
    camera_calibration_path, load_camera_calibration, load_path, validate)


PROFILE = Path(__file__).resolve().parents[1] / 'config/physical_vehicle.yaml'
K = [500.0, 0.0, 321.5, 0.0, 505.0, 238.25, 0.0, 0.0, 1.0]
D = [-0.28, 0.09, 0.0012, -0.0008, -0.012]


def write(path, **changes):
    arguments = dict(width=640, height=480, camera_name='uamc_camera', k=K, d=D)
    arguments.update(changes)
    write_camera_info(path, **arguments)
    return path


@pytest.fixture
def profile():
    return load_path(PROFILE)


def test_round_trip_keeps_every_value(tmp_path):
    path = write(tmp_path / 'camera.yaml')
    info = read_camera_info(path)
    assert (info['width'], info['height'], info['camera_name']) == (640, 480, 'uamc_camera')
    assert info['k'] == K and info['d'] == D and info['distortion_model'] == 'plumb_bob'
    assert info['p'] == [500.0, 0.0, 321.5, 0.0, 0.0, 505.0, 238.25, 0.0, 0.0, 0.0, 1.0, 0.0]
    assert info['r'] == [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]


def test_file_uses_the_camera_calibration_parsers_layout(tmp_path):
    raw = yaml.safe_load(write(tmp_path / 'camera.yaml').read_text())
    assert set(raw) == {
        'image_width', 'image_height', 'camera_name', 'camera_matrix', 'distortion_model',
        'distortion_coefficients', 'rectification_matrix', 'projection_matrix'}
    assert raw['camera_matrix'] == {'rows': 3, 'cols': 3, 'data': K}
    assert raw['distortion_coefficients'] == {'rows': 1, 'cols': 5, 'data': D}
    assert raw['projection_matrix']['rows'] == 3 and raw['projection_matrix']['cols'] == 4
    assert raw['rectification_matrix']['data'] == [1.0, 0, 0, 0, 1.0, 0, 0, 0, 1.0]


def test_four_coefficients_are_accepted(tmp_path):
    info = read_camera_info(write(tmp_path / 'c.yaml', d=D[:4]))
    assert info['d'] == D[:4]


@pytest.mark.parametrize('edit', [
    lambda raw: raw.pop('camera_matrix'),
    lambda raw: raw.update(extra=1),
    lambda raw: raw['camera_matrix'].update(rows=2),
    lambda raw: raw['camera_matrix']['data'].pop(),
    lambda raw: raw['camera_matrix']['data'].__setitem__(0, float('nan')),
    lambda raw: raw['camera_matrix']['data'].__setitem__(0, -5.0),
    lambda raw: raw['camera_matrix']['data'].__setitem__(4, 0.0),
    lambda raw: raw['camera_matrix']['data'].__setitem__(2, 700.0),  # cx outside the image
    lambda raw: raw['camera_matrix']['data'].__setitem__(5, -1.0),
    lambda raw: raw['camera_matrix']['data'].__setitem__(8, 2.0),
    lambda raw: raw['camera_matrix']['data'].__setitem__(1, 3.0),  # skew
    lambda raw: raw.update(distortion_model='equidistant'),
    lambda raw: raw['distortion_coefficients']['data'].append(0.0),  # six coefficients
    lambda raw: raw['distortion_coefficients']['data'].__setitem__(1, float('inf')),
    lambda raw: raw.update(image_width=0),
    lambda raw: raw.update(image_width='640'),
    lambda raw: raw.update(camera_name=''),
    lambda raw: raw.update(rectification_matrix={'rows': 3, 'cols': 3, 'data': [1.0] * 9}),
    lambda raw: raw['projection_matrix']['data'].__setitem__(0, 100.0),
])
def test_rejects_malformed_files(tmp_path, edit):
    path = write(tmp_path / 'camera.yaml')
    raw = yaml.safe_load(path.read_text())
    edit(raw)
    path.write_text(yaml.safe_dump(raw))
    with pytest.raises(ValueError):
        read_camera_info(path)


def test_rejects_unreadable_or_invalid_yaml(tmp_path):
    with pytest.raises(ValueError, match='camera.yaml'):
        read_camera_info(tmp_path / 'camera.yaml')
    (tmp_path / 'camera.yaml').write_text('image_width: [1\n')
    with pytest.raises(ValueError, match='invalid YAML'):
        read_camera_info(tmp_path / 'camera.yaml')
    (tmp_path / 'camera.yaml').write_text('- 1\n- 2\n')
    with pytest.raises(ValueError, match='mapping'):
        read_camera_info(tmp_path / 'camera.yaml')


def test_writer_refuses_a_bad_calibration(tmp_path):
    for changes in (dict(width=0), dict(k=K[:8]), dict(d=[0.0] * 3), dict(camera_name='bad name'),
                    dict(k=[math.nan] + K[1:])):
        with pytest.raises(ValueError):
            write(tmp_path / 'camera.yaml', **changes)
        assert not (tmp_path / 'camera.yaml').exists()


def test_profile_path_is_relative_to_the_profile_or_absolute(profile, tmp_path):
    assert camera_calibration_path(profile, PROFILE) == PROFILE.parent / 'camera_calibration.yaml'
    absolute = deepcopy(profile)
    absolute['camera']['calibration_file'] = str(tmp_path / 'x.yaml')
    assert camera_calibration_path(absolute, PROFILE) == tmp_path / 'x.yaml'


def test_profile_accepts_a_matching_calibration(profile, tmp_path):
    profile['camera']['calibration_file'] = 'camera.yaml'
    write(tmp_path / 'camera.yaml')
    info = load_camera_calibration(profile, tmp_path / 'physical_vehicle.yaml')
    assert info['k'] == K and info['d'] == D


def test_profile_rejects_a_missing_calibration(profile, tmp_path):
    with pytest.raises(ValueError, match='camera_calibration.yaml'):
        load_camera_calibration(profile, tmp_path / 'physical_vehicle.yaml')


@pytest.mark.parametrize('changes, match', [
    (dict(width=1280, height=720), 'image size'),
    (dict(width=640, height=360), 'image size'),
    (dict(camera_name='other_camera'), 'camera_name'),
])
def test_profile_rejects_a_mismatched_calibration(profile, tmp_path, changes, match):
    write(tmp_path / 'camera_calibration.yaml', **changes)
    with pytest.raises(ValueError, match=match):
        load_camera_calibration(profile, tmp_path / 'physical_vehicle.yaml')


def test_shipped_profile_names_a_calibration_file_that_is_not_committed_yet():
    # The file comes from the T9 calibration; until then the checked loader must say so.
    profile = load_path(PROFILE)
    path = camera_calibration_path(profile, PROFILE)
    assert path.parent == PROFILE.parent
    if not path.exists():
        with pytest.raises(ValueError, match='camera_calibration.yaml'):
            load_camera_calibration(profile, PROFILE)
