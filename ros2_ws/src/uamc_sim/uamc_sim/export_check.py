"""CPU check of the training recipe's export half on an untrained model (T8e).

`scripts/train.sh export-check` runs this inside a CPU PyTorch virtualenv. It runs the same recipe
functions the Kaggle kernel runs (`detector_recipe.run_export_check`): install the pinned YOLOX, build
the nano model for the repository's class list, save an untrained checkpoint, export ONNX without
decode, convert with pnnx, patch the Focus stem, package. Then it checks the layout the car's detector
requires. The model it makes detects nothing useful; the point is that the steps a GPU hour would
depend on have run.
"""
import argparse
import os
from pathlib import Path
import sys

from uamc_sim import detector_recipe, ncnn_focus_patch

CLASSES_FILE = Path(__file__).resolve().parents[2] / 'uamc_perception' / 'config' / 'uamc_classes.txt'


def onnx_output_shape(onnx_path):
    import onnx
    model = onnx.load(onnx_path)
    return [d.dim_value for d in model.graph.output[0].type.tensor_type.shape.dim]


def check(work_dir, out_dir, classes_file=CLASSES_FILE):
    classes = detector_recipe.class_list(classes_file)
    archive = detector_recipe.run_export_check(str(classes_file), work_dir, out_dir,
                                               ncnn_focus_patch.patch_focus_stem,
                                               ncnn_focus_patch.verify_focus_order)
    shape = onnx_output_shape(os.path.join(work_dir, 'uamc.onnx'))
    want = [1, detector_recipe.expected_rows(), 5 + len(classes)]
    if shape != want:
        raise SystemExit(f'ONNX output is {shape}, the detector needs {want}')
    param = Path(out_dir, 'model.param').read_text()
    if 'YoloV5Focus' not in param or 'Tensor.slice' in param:
        raise SystemExit('model.param does not have exactly the patched Focus stem')
    print(f'export check OK: ONNX output {shape}, NCNN files in {out_dir}, zip {archive}')
    write_blank_image(Path(work_dir) / 'blank.png')


def training_step_check(dataset_root, work_dir):
    """With a generated dataset: the experiment file reads it through YOLOX's own COCO loader (mosaic
    augmentation on), and one training step and one evaluation forward run on the CPU. Catches a layout
    or annotation mismatch before a GPU is rented; trains nothing."""
    import torch
    from yolox.exp import get_exp
    classes = detector_recipe.read_classes(dataset_root)
    data_dir = os.path.join(work_dir, 'yolox_data')
    detector_recipe.link_dataset(dataset_root, data_dir)
    exp_file = os.path.join(work_dir, 'uamc_exp_data.py')
    Path(exp_file).write_text(detector_recipe.experiment_source(len(classes), data_dir, epochs=2))
    exp = get_exp(exp_file, None)
    exp.data_num_workers = 0
    loader = exp.get_data_loader(batch_size=2, is_distributed=False, no_aug=False)
    images, targets, _, _ = next(iter(loader))
    model = exp.get_model()
    model.train()
    losses = model(images.float(), targets.float())
    losses['total_loss'].backward()
    model.eval()
    val_loader = exp.get_eval_loader(batch_size=2, is_distributed=False)
    val_images = next(iter(val_loader))[0]
    with torch.no_grad():
        out = model(val_images.float())
    print(f'training step OK: images {tuple(images.shape)}, loss {float(losses["total_loss"]):.3f}, '
          f'eval output {tuple(out.shape)} on {len(classes)} classes')


def write_blank_image(path):
    import cv2
    import numpy as np
    cv2.imwrite(str(path), np.full((480, 640, 3), 114, dtype=np.uint8))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--work-dir', required=True)
    parser.add_argument('--out-dir', required=True)
    parser.add_argument('--classes-file', default=str(CLASSES_FILE))
    parser.add_argument('--dataset', help='also run one CPU training step through YOLOX on this dataset')
    args = parser.parse_args(argv)
    check(args.work_dir, args.out_dir, args.classes_file)
    if args.dataset:
        training_step_check(args.dataset, args.work_dir)


if __name__ == '__main__':
    sys.exit(main())
