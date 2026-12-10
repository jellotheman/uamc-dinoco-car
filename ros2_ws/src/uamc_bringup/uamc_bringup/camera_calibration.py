"""Read and write camera_info YAML in the camera_calibration_parsers layout.

usb_cam reads this file through its ``camera_info_url``, and the offline calibration tools in
``scripts/camera_*`` write it. The checks mirror what lane_perception accepts: a pinhole matrix
``K`` with zero skew, ``plumb_bob`` distortion with 4 or 5 coefficients (or ``rational_polynomial``
with 8), an identity rectification matrix, and a projection matrix ``P`` equal to ``K`` padded
with a zero column (lane_perception takes ``P`` when ``D`` is zero and ``K`` otherwise, so the two
must agree; a ``P`` from ``getOptimalNewCameraMatrix`` is not accepted).
"""

from math import isfinite
from pathlib import Path
import re

import yaml

_NAME = re.compile(r'[A-Za-z0-9_]+')
_MAX_SIDE = 8192
_KEYS = {'image_width', 'image_height', 'camera_name', 'camera_matrix', 'distortion_model',
         'distortion_coefficients', 'rectification_matrix', 'projection_matrix'}
_IDENTITY = [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]
_COEFFICIENTS = {'plumb_bob': (4, 5), 'rational_polynomial': (8,)}
_TOLERANCE = 1e-9


def _number(value, field):
    if type(value) not in (int, float) or not isfinite(value):
        raise ValueError(f'{field}: expected a finite number, got {value!r}')
    return float(value)


def _matrix(raw, key, rows, cols, source):
    entry = raw[key]
    if (not isinstance(entry, dict) or entry.keys() != {'rows', 'cols', 'data'}
            or entry['rows'] != rows or entry['cols'] != cols
            or not isinstance(entry['data'], list) or len(entry['data']) != rows * cols):
        raise ValueError(f'{source}: {key} must have rows {rows}, cols {cols} and '
                         f'{rows * cols} data entries')
    return [_number(value, f'{source}: {key}.data[{index}]')
            for index, value in enumerate(entry['data'])]


def _side(value, field):
    if type(value) is not int or not 0 < value <= _MAX_SIDE:
        raise ValueError(f'{field}: expected an integer in (0, {_MAX_SIDE}], got {value!r}')
    return value


def _validate(raw, source):
    if not isinstance(raw, dict):
        raise ValueError(f'{source}: expected a mapping')
    if raw.keys() != _KEYS:
        raise ValueError(f'{source}: expected keys {sorted(_KEYS)}, got {sorted(map(str, raw))}')
    width = _side(raw['image_width'], f'{source}: image_width')
    height = _side(raw['image_height'], f'{source}: image_height')
    name = raw['camera_name']
    if not isinstance(name, str) or not _NAME.fullmatch(name):
        raise ValueError(f'{source}: camera_name must match [A-Za-z0-9_]+, got {name!r}')
    k = _matrix(raw, 'camera_matrix', 3, 3, source)
    fx, skew, cx, _, fy, cy = k[0], k[1], k[2], k[3], k[4], k[5]
    if not (fx > 0 and fy > 0 and 0 < cx < width and 0 < cy < height):
        raise ValueError(f'{source}: camera_matrix needs fx, fy > 0 and the principal point '
                         f'inside the {width}x{height} image, got fx {fx}, fy {fy}, '
                         f'cx {cx}, cy {cy}')
    if skew != 0 or k[3] != 0 or k[6] != 0 or k[7] != 0 or k[8] != 1:
        raise ValueError(f'{source}: camera_matrix must be [fx 0 cx; 0 fy cy; 0 0 1]')
    model = raw['distortion_model']
    if model not in _COEFFICIENTS:
        raise ValueError(f'{source}: distortion_model must be plumb_bob or rational_polynomial, '
                         f'got {model!r}')
    entry = raw['distortion_coefficients']
    count = len(entry['data']) if isinstance(entry, dict) and isinstance(
        entry.get('data'), list) else -1
    if count not in _COEFFICIENTS[model]:
        raise ValueError(f'{source}: {model} needs {" or ".join(map(str, _COEFFICIENTS[model]))} '
                         f'distortion coefficients, got {count}')
    d = _matrix(raw, 'distortion_coefficients', 1, count, source)
    r = _matrix(raw, 'rectification_matrix', 3, 3, source)
    if r != _IDENTITY:
        raise ValueError(f'{source}: rectification_matrix must be the identity')
    p = _matrix(raw, 'projection_matrix', 3, 4, source)
    expected = [fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0]
    if any(abs(a - b) > _TOLERANCE for a, b in zip(p, expected)):
        raise ValueError(f'{source}: projection_matrix must equal camera_matrix padded with a '
                         'zero column (lane_perception takes P when D is zero and K otherwise)')
    return {'width': width, 'height': height, 'camera_name': name, 'distortion_model': model,
            'k': k, 'd': d, 'r': r, 'p': p}


def read_camera_info(path):
    """Return the validated calibration in ``path`` as a dict, or raise ValueError."""
    path = Path(path)
    try:
        raw = yaml.safe_load(path.read_text())
    except OSError as error:
        raise ValueError(f'{path}: {error.strerror or error}') from error
    except yaml.YAMLError as error:
        raise ValueError(f'{path}: invalid YAML: {error}') from error
    return _validate(raw, str(path))


def camera_info_document(*, width, height, camera_name, k, d, model='plumb_bob'):
    """The YAML mapping for a calibration, validated; ``k`` is the row-major 3x3 matrix."""
    k = [float(value) for value in k]
    if len(k) != 9:
        raise ValueError(f'k: expected nine numbers, got {len(k)}')
    document = {
        'image_width': width, 'image_height': height, 'camera_name': camera_name,
        'camera_matrix': {'rows': 3, 'cols': 3, 'data': k},
        'distortion_model': model,
        'distortion_coefficients': {'rows': 1, 'cols': len(d), 'data': [float(v) for v in d]},
        'rectification_matrix': {'rows': 3, 'cols': 3, 'data': list(_IDENTITY)},
        'projection_matrix': {'rows': 3, 'cols': 4, 'data': [
            k[0], 0.0, k[2], 0.0, 0.0, k[4], k[5], 0.0, 0.0, 0.0, 1.0, 0.0]},
    }
    _validate(document, 'camera calibration')
    return document


def write_camera_info(path, **calibration):
    """Validate and write a calibration; nothing is written if it is invalid."""
    document = camera_info_document(**calibration)
    text = yaml.safe_dump(document, default_flow_style=None, sort_keys=False)
    path = Path(path)
    path.write_text(text)
    return path
