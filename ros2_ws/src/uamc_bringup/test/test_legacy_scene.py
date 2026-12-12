"""The reader of archived scene blocks (`legacy_scene`), and that scorers read scenes through it."""
from copy import deepcopy
import json
from pathlib import Path

import pytest
from uamc_bringup.legacy_scene import LEGACY_EVENT_NAMES, legacy_scene, recorded_scene
from uamc_sim.practice_scene import practice_scene

SIM = Path(__file__).resolve().parents[2] / 'uamc_sim'


def archived(name):
    return json.loads((SIM / f'test/data/legacy_{name}_scene.json').read_text())


def test_an_archived_basic_scene_gains_the_older_event_names_and_nothing_else():
    scene = archived('basic')
    result = legacy_scene(scene)
    assert result['basic'].pop('events') == {
        'stop_line': 'stop_line', 'crosswalk': 'crosswalk', 'finish': 'finish_band'} == LEGACY_EVENT_NAMES
    assert result == scene


def test_an_archived_qualification_scene_is_read_as_recorded():
    scene = archived('qualification')
    assert legacy_scene(scene) == scene
    assert 'arc' in {segment['kind'] for segment in scene['segments']}


def test_the_reader_does_not_change_what_it_is_given():
    scene = archived('basic')
    before = deepcopy(scene)
    legacy_scene(scene)
    assert scene == before


@pytest.mark.parametrize('name', ['qualification', 'basic'])
def test_a_derived_scene_is_not_legacy(name):
    derived = practice_scene(name, SIM)
    with pytest.raises(ValueError, match='Not an archived scene'):
        legacy_scene(derived)
    assert recorded_scene({'scene': derived}) is derived


def test_recorded_scene_sends_only_the_archived_revisions_through_the_legacy_reader():
    assert recorded_scene({'scene': archived('basic')})['basic']['events'] == LEGACY_EVENT_NAMES
    other = {'scene_revision': 'intermediate_route_1', 'segments': [], 'obstacles': {'absent': None}}
    assert recorded_scene({'scene': other}) is other
