"""Regenerate `test/data/practice_world_reference.json`: the Qualification and Basic worlds as the old
scene writer (`scene.py`, deleted in T8f-d step 3) drew them, frozen as data.

The old writer read the scene JSON files, now kept as `test/data/legacy_*_scene.json` (what an archived
recording's scene block holds).

Usage: python3 test/freeze_practice_reference.py SCENE_PY_FROM_COMMIT_eb54e6e OUT.json

The reference only ever needs regenerating if the practice courses are meant to move; then say so in
the commit. `test_practice_courses.py` compares `course_world`'s output with it.
"""
import importlib.util
import json
from pathlib import Path
import sys
import tempfile
import xml.etree.ElementTree as ET

SIM = Path(__file__).resolve().parents[1]


def numbers(text):
    return [float(v) for v in text.split()]


def boxes_of(path):
    world = ET.parse(path).getroot().find('world')
    lane, models = [], {}
    for model in world.findall('model'):
        name = model.attrib['name']
        if name == 'ground':
            continue
        if name == 'lane':
            for visual in model.iter('visual'):
                lane.append({'name': visual.attrib['name'], 'pose': numbers(visual.find('pose').text),
                             'size': numbers(visual.find('geometry/box/size').text),
                             'colour': visual.find('material/diffuse').text})
        else:
            models[name] = {'pose': numbers(model.find('pose').text),
                            'sizes': sorted(numbers(e.find('geometry/box/size').text)
                                            for e in model.iter() if e.tag in ('collision', 'visual'))}
    return {'lane': lane, 'models': models}


def main(scene_py, out):
    spec = importlib.util.spec_from_file_location('old_scene', scene_py)
    old = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(old)
    cases = {}
    for name, document in (('qualification', 'legacy_qualification_scene.json'), ('basic', 'legacy_basic_scene.json')):
        for obstacle in (('in_path', 'adjacent', 'absent') if name == 'qualification' else ('in_path', 'blocked', 'absent')):
            for marks in (('colour',) if name == 'qualification' else ('colour', 'white')):
                for crossing in (('clear',) if name == 'qualification' else ('occupied', 'occluded', 'clear')):
                    scene = json.loads((SIM / 'test/data' / document).read_text())
                    if 'basic' in scene:
                        scene['basic']['marks'], scene['basic']['crossing'] = marks, crossing
                    with tempfile.TemporaryDirectory() as scratch:
                        target = Path(scratch) / 'world.sdf'
                        old.write_world(SIM / 'worlds/practice_base.sdf', target, scene, obstacle)
                        cases[f'{name}/{obstacle}/{marks}/{crossing}'] = boxes_of(target)
    Path(out).write_text(json.dumps(cases, separators=(',', ':')) + '\n')


if __name__ == '__main__':
    main(*sys.argv[1:3])
