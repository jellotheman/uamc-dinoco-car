"""The notebook's dependency-free helpers (T8c): the NCNN Focus patch on real pnnx output, the dataset
check on a dataset the writer wrote, and that the committed notebook is what the builder produces."""
import json
import re
from pathlib import Path
import random
import sys

import numpy as np
import pytest

from uamc_sim import dataset_check, ncnn_focus_patch
from uamc_sim.dataset_labels import Label
from uamc_sim.dataset_writer import DatasetWriter

TRAINING = Path(__file__).resolve().parents[1] / 'training'
CLASSES = ['stop', 'parking', 'priority', 'crosswalk', 'highway_entrance', 'highway_exit',
           'roundabout', 'one_way', 'no_entry', 'traffic_light', 'pedestrian', 'obstacle_car']

# The first layers of the real pnnx 20261020 export of the official yolox_nano.onnx (416 x 416),
# and the same file after the one hand edit T8a verified against a COCO stop sign (score 0.97).
PNNX = """7767517
299 339
Input                    in0                      0 1 in0
Split                    splitncnn_0              1 4 in0 1 2 3 4
Tensor.slice             Tensor.slice_23          1 1 4 5
Tensor.slice             Tensor.slice_25          1 1 3 6
Tensor.slice             Tensor.slice_27          1 1 2 7
Tensor.slice             Tensor.slice_29          1 1 1 8
Concat                   cat_0                    4 1 5 7 6 8 9 0=0
Convolution              conv_115                 1 1 9 10 0=16 1=3 11=3 12=1 13=1 14=1 2=1 3=1 4=1 5=1 6=1728
Swish                    silu_18                  1 1 10 11
"""
PATCHED = """7767517
294 331
Input                    in0                      0 1 in0
YoloV5Focus              focus                    1 1 in0 9
Convolution              conv_115                 1 1 9 10 0=16 1=3 11=3 12=1 13=1 14=1 2=1 3=1 4=1 5=1 6=1728
Swish                    silu_18                  1 1 10 11
"""


def test_focus_stem_becomes_one_layer_exactly_as_the_hand_edit_that_worked():
    assert ncnn_focus_patch.patch_focus_stem(PNNX) == PATCHED


def test_an_already_patched_param_is_left_alone():
    assert ncnn_focus_patch.patch_focus_stem(PATCHED) == PATCHED


@pytest.mark.parametrize('broken', [
    PNNX.replace('Tensor.slice             Tensor.slice_29', 'Reshape                  Tensor.slice_29'),        # a slice is something else
    PNNX.replace('4 1 5 7 6 8 9', '4 1 5 6 7 8 9'),             # a different concat order
    PNNX.replace('Split  ', 'Reshape'),                          # no split of the input
    'not a param file\n'])
def test_another_layout_is_refused_not_guessed_at(broken):
    with pytest.raises(ValueError):
        ncnn_focus_patch.patch_focus_stem(broken)


def written_dataset(root, split_of_session):
    writer = DatasetWriter(root, CLASSES, 640, 480)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    for number, (session, split) in enumerate(split_of_session.items()):
        labels = [Label('s', 'stop', (100.0, 100.0, 140.0, 130.0), 1.0, 0.0, 1.0)] if number % 2 == 0 else []
        writer.add_frame(split, session, f'{session}_00000', image, labels, 1.0 if labels else None)
    writer.finish({'fx': 1}, {})
    return root


def test_dataset_check_counts_what_the_writer_wrote(tmp_path):
    root = written_dataset(tmp_path, {'s00': 'train', 's01': 'val', 's02': 'holdout', 's03': 'train'})
    report = dataset_check.check_dataset(root)
    assert report['counts']['train']['stop'] == 1 and report['counts']['holdout']['stop'] == 1
    assert report['counts']['val']['stop'] == 0
    assert report['frames'] == {'train': 2, 'val': 1, 'holdout': 1}
    assert any('no training example of' in w and 'parking' in w for w in report['warnings'])


def test_a_box_cut_by_the_left_or_top_edge_is_written_inside_the_image(tmp_path):
    # A sign half out of the frame is clipped to x = 0; the six-decimal YOLO centre and width can then
    # put its left edge a rounding step below 0 (seen in the T8g sample: 0.057405 - 0.114811 / 2); the
    # writer rounds the edges inwards instead, and the strict check passes.
    writer = DatasetWriter(tmp_path, CLASSES, 640, 480)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    for session, split in (('s00', 'train'), ('s01', 'val'), ('s02', 'holdout')):
        writer.add_frame(split, session, f'{session}_00000', image,
                         [Label('s', 'stop', (0.0, 0.0, 73.479, 69.5), 1.0, 0.0, 1.0)], 1.0)
    writer.finish({'fx': 1}, {})
    assert dataset_check.check_dataset(tmp_path)['counts']['train']['stop'] == 1
    cx, cy, w, h = (float(v) for v in (tmp_path / 'labels/train/s00_00000.txt').read_text().split()[1:])
    assert cx - w / 2 >= 0 and cy - h / 2 >= 0


def test_dataset_check_refuses_a_session_in_two_splits(tmp_path):
    root = written_dataset(tmp_path, {'s00': 'train', 's01': 'val', 's02': 'holdout'})
    # Move one frame of session s00 into the hold-out: the split is no longer by whole sessions.
    writer = DatasetWriter(tmp_path / 'b', CLASSES, 640, 480)
    image = np.zeros((480, 640, 3), dtype=np.uint8)
    for split in ('train', 'val', 'holdout'):
        writer.add_frame(split, 's00', f's00_{split}', image, [], None)
    writer.finish({}, {})
    with pytest.raises(ValueError, match='more than one split'):
        dataset_check.check_dataset(tmp_path / 'b')


def test_dataset_check_refuses_categories_out_of_order(tmp_path):
    root = written_dataset(tmp_path, {'s00': 'train', 's01': 'val', 's02': 'holdout'})
    path = root / 'annotations/instances_train.json'
    document = json.loads(path.read_text())
    first, second = document['categories'][:2]
    first['name'], second['name'] = second['name'], first['name']   # names no longer in class-list order
    path.write_text(json.dumps(document))
    with pytest.raises(ValueError, match='categories'):
        dataset_check.check_dataset(root)


def test_the_committed_notebook_is_the_builders_output_and_a_valid_nbformat_4_document():
    sys.path.insert(0, str(TRAINING))
    try:
        import build_notebook
    finally:
        sys.path.remove(str(TRAINING))
    committed = json.loads((TRAINING / 'uamc_yolox_nano.ipynb').read_text())
    assert committed == build_notebook.build()
    assert committed['nbformat'] == 4 and committed['nbformat_minor'] >= 5
    ids = [cell['id'] for cell in committed['cells']]
    assert len(ids) == len(set(ids))
    for cell in committed['cells']:
        assert cell['cell_type'] in ('markdown', 'code')
        assert isinstance(cell['source'], list) and all(isinstance(line, str) for line in cell['source'])
        if cell['cell_type'] == 'code':
            assert cell['outputs'] == [] and cell['execution_count'] is None   # committed without outputs


def test_the_notebook_keeps_the_agpl_option_off_and_says_why():
    notebook = json.loads((TRAINING / 'uamc_yolox_nano.ipynb').read_text())
    text = '\n'.join(''.join(c['source']) for c in notebook['cells'])
    assert 'USE_ULTRALYTICS = False' in text
    assert 'AGPL' in text
    assert 'YOLOX' in text and 'Apache-2.0' in text
    assert '416' in text and '320' in text


def test_the_notebook_code_cells_compile_and_embed_the_tested_helpers():
    notebook = json.loads((TRAINING / 'uamc_yolox_nano.ipynb').read_text())
    sources = [''.join(c['source']) for c in notebook['cells'] if c['cell_type'] == 'code']
    for number, source in enumerate(sources):
        # Cell magics (`!cmd`, `%cd`) are not Python: blank them for the syntax check only.
        python = '\n'.join(re.sub(r'^(\s*)(![^=]|%[a-z]).*$', r'\1pass', line) for line in source.splitlines())
        compile(python, f'cell {number}', 'exec')
    joined = '\n'.join(sources)
    assert 'def patch_focus_stem' in joined and 'def check_dataset' in joined


# Layout B (T8e): the stem pnnx writes for an ONNX exported with current PyTorch (torch 2.15, pnnx
# 20261020, 416 x 320): rows first, then columns. The slice attributes only exist in pnnx's own
# .pnnx.param, so the order is proven there.
NESTED = """7767517
303 343
Input                    in0                      0 1 in0
Split                    splitncnn_0              1 2 in0 1 2
Tensor.slice             Tensor.slice_22          1 1 2 3
Split                    splitncnn_1              1 2 3 4 5
Tensor.slice             Tensor.slice_23          1 1 5 6
Tensor.slice             Tensor.slice_24          1 1 4 7
Tensor.slice             Tensor.slice_25          1 1 1 8
Split                    splitncnn_2              1 2 8 9 10
Tensor.slice             Tensor.slice_26          1 1 10 11
Tensor.slice             Tensor.slice_27          1 1 9 12
Concat                   cat_0                    4 1 6 11 7 12 13 0=0
Convolution              conv_115                 1 1 13 14 0=16 1=3 11=3 12=1 13=1 14=1 2=1 3=1 4=1 5=1 6=1728
Swish                    silu_18                  1 1 14 15
"""
NESTED_PNNX = """7767517
265 264
pnnx.Input               in0                      0 1 0
Tensor.slice             Tensor.slice_22          1 1 0 1 dim=2 end=2147483647 start=0 step=2
Tensor.slice             Tensor.slice_23          1 1 1 2 dim=3 end=2147483647 start=0 step=2
Tensor.slice             Tensor.slice_24          1 1 1 3 dim=3 end=2147483647 start=1 step=2
Tensor.slice             Tensor.slice_25          1 1 0 4 dim=2 end=2147483647 start=1 step=2
Tensor.slice             Tensor.slice_26          1 1 4 5 dim=3 end=2147483647 start=0 step=2
Tensor.slice             Tensor.slice_27          1 1 4 6 dim=3 end=2147483647 start=1 step=2
torch.cat                torch.cat_1              4 1 2 5 3 6 7 dim=1
nn.Conv2d                conv2d_0                 1 1 7 8 bias=True in_channels=12
"""
NESTED_PATCHED = """7767517
294 331
Input                    in0                      0 1 in0
YoloV5Focus              focus                    1 1 in0 13
Convolution              conv_115                 1 1 13 14 0=16 1=3 11=3 12=1 13=1 14=1 2=1 3=1 4=1 5=1 6=1728
Swish                    silu_18                  1 1 14 15
"""


def test_nested_focus_stem_from_current_pytorch_becomes_one_layer_with_correct_counts():
    assert ncnn_focus_patch.patch_focus_stem(NESTED) == NESTED_PATCHED
    assert ncnn_focus_patch.patch_focus_stem(NESTED_PATCHED) == NESTED_PATCHED


def test_the_focus_order_is_proven_from_the_pnnx_param():
    assert ncnn_focus_patch.verify_focus_order(NESTED_PNNX) is True
    # the official export's layout (one four-way split): same proof, other numbering
    assert ncnn_focus_patch.verify_focus_order(NESTED_PNNX.replace('torch.cat_1              4 1 2 5 3 6 7',
                                                                   'torch.cat_1              4 1 2 5 3 6 7')) is True


@pytest.mark.parametrize('broken', [
    NESTED_PNNX.replace('4 1 2 5 3 6 7', '4 1 2 3 5 6 7'),                 # top-left, top-right, bottom-left ...
    NESTED_PNNX.replace('dim=3 end=2147483647 start=1 step=2\nTensor.slice             Tensor.slice_25',
                        'dim=3 end=2147483647 start=1 step=1\nTensor.slice             Tensor.slice_25'),  # step 1
    NESTED_PNNX.replace('dim=1\n', 'dim=2\n'),                             # joined along the wrong axis
    NESTED_PNNX.replace('torch.cat                torch.cat_1              4 1', 'torch.add                torch.cat_1              4 1'),
    'no stem here\nat all\n'])
def test_a_stem_that_is_not_the_yolox_focus_is_refused(broken):
    with pytest.raises(ValueError):
        ncnn_focus_patch.verify_focus_order(broken)


@pytest.mark.parametrize('broken', [
    NESTED.replace('Tensor.slice_27          1 1 9 12', 'Reshape                  Tensor.slice_27          1 1 9 12'),
    NESTED.replace('4 1 6 11 7 12 13', '4 1 6 11 7 7 13'),
    NESTED.replace('4 1 6 11 7 12 13', '4 1 6 11 7 99 13'),
    NESTED.replace('Tensor.slice_27          1 1 9 12', 'Tensor.slice_27          1 1 77 12')])
def test_another_nested_layout_is_refused_not_guessed_at(broken):
    with pytest.raises(ValueError):
        ncnn_focus_patch.patch_focus_stem(broken)
