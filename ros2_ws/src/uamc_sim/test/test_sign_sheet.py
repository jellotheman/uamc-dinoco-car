"""Sign faces cut from the organiser's sheet (T8d)."""
from pathlib import Path

import numpy as np
from PIL import Image
import pytest

from uamc_sim import sign_art, sign_sheet

TEXTURES = Path(__file__).resolve().parents[1] / 'textures'


def synthetic_sheet():
    page = np.full((300, 200, 3), 255, np.uint8)
    # three rows, three columns of coloured blocks of different sizes
    for row, top in enumerate((20, 110, 200)):
        for col, left in enumerate((15, 80, 140)):
            height, width = (60, 40) if (row, col) == (1, 1) else (50, 50)
            page[top:top + height, left:left + width] = (200, 10 * row, 10 * col)
    return Image.fromarray(page)


def test_find_faces_returns_nine_row_major_ink_boxes():
    boxes = sign_sheet.find_faces(synthetic_sheet())
    assert len(boxes) == 9
    assert boxes[0] == (15, 20, 65, 70)
    assert boxes[4] == (80, 110, 120, 170)
    assert boxes[8] == (140, 200, 190, 250)


def test_find_faces_refuses_a_page_that_is_not_a_three_by_three_grid():
    with pytest.raises(ValueError):
        sign_sheet.find_faces(Image.new('RGB', (100, 100), 'white'))


def test_cut_face_fills_the_square_with_the_longest_side_and_keeps_aspect():
    face = sign_sheet.cut_face(synthetic_sheet(), (80, 110, 120, 170))   # 40 wide, 60 tall
    assert face.size == (sign_sheet.SIZE, sign_sheet.SIZE)
    ink = np.asarray(face).min(axis=2) < sign_sheet.INK_BELOW
    rows, cols = np.flatnonzero(ink.any(axis=1)), np.flatnonzero(ink.any(axis=0))
    assert rows[-1] - rows[0] + 1 == sign_sheet.SIZE - 2 * sign_sheet.MARGIN
    assert cols[-1] - cols[0] + 1 == pytest.approx((sign_sheet.SIZE - 2 * sign_sheet.MARGIN) * 40 / 60, abs=1)
    assert abs((cols[0] + cols[-1]) / 2 - sign_sheet.SIZE / 2) <= 1     # centred


def test_the_sheet_names_are_the_nine_detector_sign_classes():
    assert len(set(sign_sheet.GRID_ORDER)) == 9
    assert set(sign_sheet.FROM_SHEET) | set(sign_art.ART) == set(sign_sheet.GRID_ORDER)
    assert not set(sign_sheet.FROM_SHEET) & set(sign_art.ART)


def test_organiser_sheet_is_kept_with_its_licence_note():
    assert sign_sheet.sheet_pdf().is_file()
    assert 'MIT' in (sign_sheet.sheet_pdf().parent / 'README.md').read_text()


def test_committed_textures_are_what_the_script_cuts_from_the_organiser_pdf():
    pytest.importorskip('pypdfium2')
    faces = sign_sheet.cut_sheet(sign_sheet.render_sheet())
    for name in sign_sheet.FROM_SHEET:
        committed = np.asarray(Image.open(TEXTURES / f'{name}.png').convert('RGB')).astype(int)
        cut = np.asarray(faces[name]).astype(int)
        assert np.abs(committed - cut).mean() < 1.0, name


def test_every_sheet_face_has_ink_in_every_expected_colour_family():
    pytest.importorskip('pypdfium2')
    faces = sign_sheet.cut_sheet(sign_sheet.render_sheet())
    mean = {name: np.asarray(face).reshape(-1, 3).mean(axis=0) for name, face in faces.items()}
    assert mean['stop'][0] > mean['stop'][2] + 40        # red
    assert mean['one_way'][2] > mean['one_way'][0] + 40  # blue
    assert mean['highway_entrance'][1] > mean['highway_entrance'][0] # green sign
