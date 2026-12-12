"""The sim's sign textures use the detector's class names (T8b): one canonical name per sign."""
from pathlib import Path

from ament_index_python.packages import get_package_share_path

from uamc_sim import sign_art, sign_sheet

TEXTURES = Path(__file__).resolve().parents[1] / 'textures'


def detector_classes():
    text = (get_package_share_path('uamc_perception') / 'config/uamc_classes.txt').read_text()
    return [line.strip() for line in text.splitlines() if line.strip() and not line.startswith('#')]


def test_every_texture_is_drawn_by_sign_art_or_cut_from_the_organiser_sheet_and_back():
    assert {path.stem for path in TEXTURES.glob('*.png')} == set(sign_art.ART) | set(sign_sheet.FROM_SHEET)


def test_all_nine_sign_classes_have_a_texture():
    classes = detector_classes()
    signs = set(classes[:classes.index('traffic_light')])
    assert signs == {path.stem for path in TEXTURES.glob('*.png')}


def test_every_sign_texture_is_a_class_of_the_detector_under_the_same_name():
    # The organiser's page calls it the priority sign; the overlay's `signs[].type`, the sim's
    # texture and the class list all say `priority`, with no alias table anywhere.
    classes = detector_classes()
    assert 'priority' in classes and 'yield' not in classes
    assert {path.stem for path in TEXTURES.glob('*.png')} <= set(classes)
