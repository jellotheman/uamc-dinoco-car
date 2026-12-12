"""The Qualification and Basic worlds drawn from the overlay courses match `scene.py`'s (T8f-d).

Temporary: `scene.py` is the reference until step 3 of T8f-d deletes it, and this file goes with it.
Every variant is written both ways; the models (obstacles, crossing boxes) must agree exactly and the
two top-down renders (`uamc_sim.topdown`) must show the same paint. Set UAMC_COMPARE_DIR to keep the
two worlds, both renders and a difference image of every case.
"""
import json
import os
from pathlib import Path
import xml.etree.ElementTree as ET

import cv2
import numpy as np
import pytest
from uamc_sim import course_world, scene, topdown

from test_practice_courses import BASE, SIM, TEXTURES, snapshot_of

MM_PER_PX = 2.0


def legacy_scene(name, marks, crossing):
    document = json.loads((SIM / ('config/practice.json' if name == 'qualification'
                                  else 'config/basic_practice.json')).read_text())
    if 'basic' in document:
        document['basic']['marks'] = marks
        document['basic']['crossing'] = crossing
    return document


def models(path):
    world = ET.parse(path).getroot().find('world')
    found = {}
    for model in world.findall('model'):
        pose = model.find('pose')
        found[model.attrib['name']] = (
            pose.text if pose is not None else None,
            sorted((v.attrib['name'], v.find('geometry/box/size').text)
                   for v in model.iter('visual') if v.find('geometry/box/size') is not None))
    return found


CASES = [('qualification', obstacle, 'colour', 'clear') for obstacle in ('in_path', 'adjacent', 'absent')] + [
    ('basic', obstacle, marks, crossing)
    for obstacle in ('in_path', 'blocked', 'absent')
    for marks in ('colour', 'white')
    for crossing in ('occupied', 'occluded', 'clear')]


def test_the_qualification_arc_and_second_straight_agree_to_a_pixel_at_half_a_millimetre(tmp_path):
    manifest, snapshot = snapshot_of('qualification')
    old, new = tmp_path / 'scene.sdf', tmp_path / 'course.sdf'
    scene.write_world(BASE, old, legacy_scene('qualification', 'colour', 'clear'), 'absent')
    course_world.write_course_world(BASE, new, snapshot, manifest, TEXTURES, variant={'obstacle': 'absent'})
    grid = topdown.Grid(1.3, -0.3, 4.6, 2.3, 0.5)
    old_paint, new_paint = (topdown.paint_mask(topdown.render(path, grid)) for path in (old, new))
    assert topdown.paint_agreement(new_paint, old_paint, 1).precision == 1.0
    assert topdown.paint_agreement(new_paint, old_paint, 1).recall == 1.0
    difference = (old_paint ^ new_paint).astype(np.uint8)
    # What differs is a one-pixel fringe along the edges (the rasteriser, and the lines' ends moved
    # by under 0.5 mm along the lane): nothing survives a two-pixel erosion.
    assert cv2.erode(difference, np.ones((2, 2), np.uint8)).sum() == 0
    assert difference.sum() <= 0.01 * old_paint.sum()


@pytest.mark.parametrize('name,obstacle,marks,crossing', CASES)
def test_the_overlay_course_world_matches_the_scene_writers(tmp_path, name, obstacle, marks, crossing):
    manifest, snapshot = snapshot_of(name)
    case = f'{name}_{obstacle}_{marks}_{crossing}'
    keep = Path(os.environ['UAMC_COMPARE_DIR']) if os.environ.get('UAMC_COMPARE_DIR') else None
    if keep is not None:
        keep.mkdir(parents=True, exist_ok=True)
    old, new = (keep or tmp_path) / f'{case}_scene.sdf', (keep or tmp_path) / f'{case}_course.sdf'
    scene.write_world(BASE, old, legacy_scene(name, marks, crossing), obstacle)
    variant = {'obstacle': obstacle}
    if name == 'basic':
        variant.update(crossing=crossing, style=f'basic_{marks}')
    course_world.write_course_world(BASE, new, snapshot, manifest, TEXTURES, variant=variant)

    # Obstacles and crossing boxes: the same models at the same poses and sizes. The lane's paint
    # boxes differ in name only (graph edge IDs); the render below compares what they show.
    old_models, new_models = models(old), models(new)
    assert set(old_models) == set(new_models)
    for key in old_models:
        if key != 'lane':
            assert old_models[key] == new_models[key], key

    grid = topdown.Grid(-1.0, -1.0, 8.0, 1.0, MM_PER_PX) if name == 'basic' else \
        topdown.Grid(-1.0, -1.0, 5.5, 3.0, MM_PER_PX)
    a, b = topdown.render(old, grid), topdown.render(new, grid)
    old_paint, new_paint = topdown.paint_mask(a), topdown.paint_mask(b)
    assert old_paint.sum() > 0
    if keep is not None:
        cv2.imwrite(str(keep / f'{case}_scene.png'), a)
        cv2.imwrite(str(keep / f'{case}_course.png'), b)
        difference = np.zeros(a.shape, np.uint8)
        difference[(a != b).any(axis=2)] = (0, 0, 255)
        cv2.imwrite(str(keep / f'{case}_difference.png'), difference)
    # The chord corners are mitred, not cut at the radius: under 0.4 mm of difference, a fraction
    # of a 2 mm pixel. Every painted pixel is within one pixel of the other world's paint, and the
    # painted area differs by a few per cent at most (anti-aliased edges).
    agreement = topdown.paint_agreement(new_paint, old_paint, 1)
    assert agreement.precision == 1.0 and agreement.recall == 1.0, agreement
    assert abs(int(new_paint.sum()) - int(old_paint.sum())) <= 0.02 * int(old_paint.sum())
    # Pixel by pixel: how many pixels of the whole picture differ at all.
    differing = int((a != b).any(axis=2).sum())
    if keep is not None:
        with (keep / 'summary.txt').open('a') as summary:
            summary.write(f'{case}: {a.shape[1]}x{a.shape[0]} px at {MM_PER_PX} mm, painted scene '
                          f'{int(old_paint.sum())} course {int(new_paint.sum())}, differing pixels '
                          f'{differing}, precision {agreement.precision:.4f} recall {agreement.recall:.4f}\n')
    assert differing <= 0.002 * a.shape[0] * a.shape[1], differing   # Basic: 0 (identical)
