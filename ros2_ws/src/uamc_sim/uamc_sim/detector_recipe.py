"""The one training recipe for the car's detector (Increment 3, T8e, decision D5).

YOLOX-nano (Apache-2.0, the Megvii YOLOX project) trained on the simulator dataset, exported to ONNX
without decoding, converted to NCNN with pnnx, the Focus stem patched, and packaged as the four
files the detector loads. The Colab notebook and the Kaggle script kernel both run exactly these
functions, so there is one copy of the recipe: `build_notebook.py` and `kaggle_train.py` embed this
file's source verbatim and a test fails if what they embed differs from it.

Standard library only, on purpose: it runs in a fresh Colab or Kaggle runtime that has no ROS.
It never imports torch itself; the one place torch is needed (the untrained checkpoint for the CPU
check) runs in a child process. `check_dataset`, `patch_focus_stem` and `verify_focus_order` (the other tested,
dependency-free helpers) are passed in by the caller so that the embedded form needs no imports from
the repository.
"""
import glob
import hashlib
import json
import os
import shutil
import subprocess
import sys
import textwrap
import zipfile

YOLOX_REPO = 'https://github.com/Megvii-BaseDetection/YOLOX.git'
YOLOX_TAG = '0.3.0'
PRETRAINED_URL = 'https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.pth'
INPUT_W, INPUT_H = 416, 320     # the car's detector input; multiples of 32
EPOCHS = 80
BATCH_SIZE = 32
EXP_NAME = 'uamc_yolox_nano'
# YOLOX's own requirements.txt is not used: it lists the non-headless OpenCV unpinned, which needs
# NumPy 2, so pip backtracks through many OpenCV wheels for minutes when NumPy is held at 1. These
# resolve at once. Python 3.12 (this PC's WSL) is pinned to NumPy 1.26 and matching wheels. Kaggle's image
# runs Python 3.13, where NumPy 1.26 and scikit-image 0.24 have no wheels (the first real run failed
# building scikit-image): there NumPy 2 is used, which YOLOX 0.3.0 works with (only its unused VOC
# evaluator touches a removed NumPy alias). torch and torchvision come with the runtime.
COMMON_PACKAGES = ('onnx', 'pnnx==20261020', 'loguru', 'tqdm', 'Pillow', 'thop', 'ninja', 'tabulate', 'psutil',
                   'pycocotools', 'tensorboard')
PINNED_FOR_PYTHON_312 = ('numpy==1.26.4', 'opencv-python-headless==4.10.0.84', 'scikit-image==0.24.0',
                         'onnx==1.17.0')
FOR_PYTHON_313_UP = ('numpy>=2.1', 'opencv-python-headless', 'scikit-image')


def pip_packages(version_info=None):
    version = tuple(version_info or sys.version_info)[:2]
    if version >= (3, 13):
        return FOR_PYTHON_313_UP + COMMON_PACKAGES
    return PINNED_FOR_PYTHON_312 + tuple(p for p in COMMON_PACKAGES if p != 'onnx')


PACKAGE_NAME = 'uamc_detector_ncnn'
PACKAGE_FILES = ('model.param', 'model.bin', 'uamc_classes.txt', 'detector_params.yaml', 'recipe.json')


def run(command, cwd=None, log=None):
    """Run a command, echo its output (and append it to `log` when given), raise on a failure."""
    print('$', ' '.join(str(c) for c in command), flush=True)
    process = subprocess.Popen([str(c) for c in command], cwd=cwd, stdout=subprocess.PIPE,
                               stderr=subprocess.STDOUT, text=True)
    sink = open(log, 'a') if log else None
    try:
        for line in process.stdout:
            print(line, end='')
            if sink:
                sink.write(line)
    finally:
        if sink:
            sink.close()
    if process.wait() != 0:
        raise subprocess.CalledProcessError(process.returncode, command)


def experiment_source(num_classes, data_dir, input_w=INPUT_W, input_h=INPUT_H, epochs=EPOCHS):
    """The YOLOX experiment file (text). YOLOX-nano is depth 0.33, width 0.25, depthwise convolutions
    (exps/default/yolox_nano.py); the input is (height, width)."""
    eval_interval = max(1, min(5, epochs))
    return textwrap.dedent(f'''\
        import os
        from yolox.exp import Exp as MyExp


        class Exp(MyExp):
            def __init__(self):
                super().__init__()
                self.depth, self.width = 0.33, 0.25
                self.num_classes = {int(num_classes)}
                self.data_dir = {str(data_dir)!r}
                self.train_ann, self.val_ann = "instances_train.json", "instances_val.json"
                self.input_size = ({int(input_h)}, {int(input_w)})
                self.test_size = ({int(input_h)}, {int(input_w)})
                self.random_size = (8, 14)
                self.mosaic_scale, self.mosaic_prob = (0.5, 1.5), 0.5
                self.enable_mixup = False
                self.max_epoch = {int(epochs)}
                self.warmup_epochs = {min(3, int(epochs))}
                self.no_aug_epochs = {min(10, int(epochs) // 8)}
                self.eval_interval = {eval_interval}
                self.data_num_workers = 2
                self.exp_name = {EXP_NAME!r}

            def get_model(self, sublinear=False):
                import torch.nn as nn
                from yolox.models import YOLOX, YOLOPAFPN, YOLOXHead

                def init_yolo(m):
                    for layer in m.modules():
                        if isinstance(layer, nn.BatchNorm2d):
                            layer.eps, layer.momentum = 1e-3, 0.03

                if "model" not in self.__dict__:
                    channels = [256, 512, 1024]
                    backbone = YOLOPAFPN(self.depth, self.width, in_channels=channels, act=self.act, depthwise=True)
                    head = YOLOXHead(self.num_classes, self.width, in_channels=channels, act=self.act, depthwise=True)
                    self.model = YOLOX(backbone, head)
                self.model.apply(init_yolo)
                self.model.head.initialize_biases(1e-2)
                return self.model
        ''')


def class_list(path):
    """Class names, one per line, `#` comments and blank lines skipped (the detector's own rule)."""
    with open(path) as handle:
        lines = [line.strip() for line in handle]
    return [line for line in lines if line and not line.startswith('#')]


def read_classes(dataset_root):
    return class_list(os.path.join(dataset_root, 'classes.txt'))


def find_dataset_root(search_dir):
    """The directory under `search_dir` that holds classes.txt and annotations/ (a zipped dataset may
    add one folder level, and Kaggle unpacks an uploaded zip next to the file). A zip found instead is
    extracted beside itself first."""
    def search():
        for root, dirs, names in os.walk(search_dir):
            if 'classes.txt' in names and 'annotations' in dirs:
                return root
        return None
    found = search()
    if found:
        return found
    for archive in sorted(glob.glob(os.path.join(search_dir, '**', '*.zip'), recursive=True)):
        target = os.path.join(os.path.dirname(archive), 'unpacked_' + os.path.basename(archive)[:-4])
        with zipfile.ZipFile(archive) as bundle:
            bundle.extractall(target)
        found = search()
        if found:
            return found
    raise FileNotFoundError(f'no UAMC dataset (classes.txt next to annotations/) under {search_dir}')


def link_dataset(dataset_root, data_dir):
    """YOLOX reads COCO layout: data_dir/annotations, train2017, val2017. Link the generator's folders."""
    os.makedirs(data_dir, exist_ok=True)
    for link, target in (('train2017', 'images/train'), ('val2017', 'images/val'), ('annotations', 'annotations')):
        path = os.path.join(data_dir, link)
        if os.path.lexists(path):
            os.remove(path)
        os.symlink(os.path.join(dataset_root, target), path)


def setup_yolox(workdir, run=run, tag=YOLOX_TAG, pretrained=True):
    """Clone the pinned YOLOX release, install it, and fetch the COCO-pretrained nano checkpoint.
    Returns (yolox_dir, checkpoint or None). Safe to call twice."""
    os.makedirs(workdir, exist_ok=True)
    yolox_dir = os.path.join(workdir, 'YOLOX')
    if not os.path.isdir(os.path.join(yolox_dir, 'yolox')):
        run(['git', 'clone', '--depth', '1', '--branch', tag, YOLOX_REPO, yolox_dir])
    pip = [sys.executable, '-m', 'pip', 'install', '-q']
    run(pip + list(pip_packages()))
    run(pip + ['-e', yolox_dir, '--no-build-isolation', '--no-deps'])
    checkpoint = None
    if pretrained:
        checkpoint = os.path.join(workdir, 'yolox_nano.pth')
        if not os.path.exists(checkpoint):
            run(['curl', '-sSL', '--fail', '-o', checkpoint, PRETRAINED_URL])
    return yolox_dir, checkpoint


def train_command(exp_file, batch_size, checkpoint, devices=1):
    command = [sys.executable, 'tools/train.py', '-f', exp_file, '-d', str(devices), '-b', str(batch_size)]
    if devices >= 1 and _cuda_available():
        command += ['--fp16', '-o']
    if checkpoint:
        command += ['-c', checkpoint]
    return command


def _cuda_available():
    return os.path.exists('/proc/driver/nvidia/version') or shutil.which('nvidia-smi') is not None


def train(yolox_dir, exp_file, batch_size, checkpoint, run=run, log=None):
    run(train_command(exp_file, batch_size, checkpoint), cwd=yolox_dir, log=log)


def pick_checkpoint(yolox_dir):
    """The best checkpoint on the validation split, else the latest (a run too short to evaluate)."""
    folder = os.path.join(yolox_dir, 'YOLOX_outputs', EXP_NAME)
    for name in ('best_ckpt.pth', 'latest_ckpt.pth'):
        path = os.path.join(folder, name)
        if os.path.exists(path):
            return path
    raise FileNotFoundError(f'training left no checkpoint in {folder}')


# YOLOX 0.3.0's own tools/export_onnx.py calls `torch.onnx._export`, which current PyTorch has removed,
# and it reports the failure through a logger decorator that still exits 0. This does the same export
# (SiLU replaced by YOLOX's exportable SiLU, raw head output, no decode) with the public API.
EXPORT_SCRIPT = """\
import sys
import torch
from torch import nn
from yolox.exp import get_exp
from yolox.models.network_blocks import SiLU
from yolox.utils import replace_module

exp_file, checkpoint, output = sys.argv[1:4]
exp = get_exp(exp_file, None)
model = exp.get_model()
state = torch.load(checkpoint, map_location="cpu", weights_only=False)
model.load_state_dict(state["model"] if "model" in state else state)
model.eval()
model = replace_module(model, nn.SiLU, SiLU)
model.head.decode_in_inference = False          # the car's detector decodes the grid and strides itself
dummy = torch.randn(1, 3, exp.test_size[0], exp.test_size[1])
kwargs = dict(input_names=["images"], output_names=["output"], opset_version=11)
try:
    torch.onnx.export(model, dummy, output, dynamo=False, **kwargs)   # the TorchScript exporter pnnx expects
except TypeError:                                                      # PyTorch before the dynamo switch
    torch.onnx.export(model, dummy, output, **kwargs)
print("wrote", output)
"""


def export_onnx(yolox_dir, exp_file, checkpoint, onnx_path, run=run):
    """ONNX of the raw head (1 x 3 x H x W in, rows x (5 + classes) out), NOT decoded in the graph.
    Raises if no ONNX file came out."""
    script = os.path.join(os.path.dirname(os.path.abspath(onnx_path)), 'uamc_export_onnx.py')
    with open(script, 'w') as handle:
        handle.write(EXPORT_SCRIPT)
    if os.path.exists(onnx_path):
        os.remove(onnx_path)
    run([sys.executable, script, exp_file, checkpoint, onnx_path], cwd=yolox_dir)
    if not os.path.exists(onnx_path) or os.path.getsize(onnx_path) == 0:
        raise FileNotFoundError(f'the ONNX export wrote no {onnx_path}')


def find_pnnx():
    found = shutil.which('pnnx')
    if found:
        return found
    beside = os.path.join(os.path.dirname(sys.executable), 'pnnx')
    if os.path.exists(beside):
        return beside
    raise FileNotFoundError('pnnx not found: `pip install pnnx`, or put a release binary on the PATH')


def onnx_to_ncnn(onnx_path, out_dir, patch_focus_stem, verify_focus_order, input_w=INPUT_W, input_h=INPUT_H,
                run=run):
    """pnnx (fp32, the Pi runs it as exported), then the Focus patch. Writes model.param/model.bin
    in `out_dir`; raises if a Tensor.slice layer is left, which NCNN cannot load."""
    os.makedirs(out_dir, exist_ok=True)
    work = os.path.dirname(os.path.abspath(onnx_path))
    stem = os.path.splitext(os.path.basename(onnx_path))[0]
    run([find_pnnx(), os.path.basename(onnx_path), f'inputshape=[1,3,{int(input_h)},{int(input_w)}]', 'fp16=0'],
        cwd=work)
    with open(os.path.join(work, stem + '.pnnx.param')) as handle:
        verify_focus_order(handle.read())      # the slices ARE YOLOX's Focus order (the NCNN text cannot show it)
    with open(os.path.join(work, stem + '.ncnn.param')) as handle:
        text = handle.read()
    patched = patch_focus_stem(text)
    if 'Tensor.slice' in patched:
        raise ValueError('a Tensor.slice layer is left in the NCNN param: NCNN cannot load this model')
    with open(os.path.join(out_dir, 'model.param'), 'w') as handle:
        handle.write(patched)
    shutil.copyfile(os.path.join(work, stem + '.ncnn.bin'), os.path.join(out_dir, 'model.bin'))


def detector_params_text(input_w=INPUT_W, input_h=INPUT_H, directory='/ABSOLUTE/PATH'):
    """The detector node's parameter file for these files (the same file runs the node and the
    offline evaluation). BGR 0-255 input, no mean or normalisation: do not set rgb_input, mean, norm."""
    return textwrap.dedent(f'''\
        # Fill in the directory where you unzipped this (train.sh does it for you).
        object_detector:
          ros__parameters:
            model_param: {directory}/model.param
            model_bin: {directory}/model.bin
            class_names_file: {directory}/uamc_classes.txt
            input_name: in0
            output_name: out0
            input_width: {int(input_w)}
            input_height: {int(input_h)}
            rgb_input: false
            score_threshold: 0.4
        ''')


def package(out_dir, classes_file, settings, input_w=INPUT_W, input_h=INPUT_H, notes=None):
    """Add the classes, parameter file and a recipe record next to model.param/model.bin, and zip."""
    for name in ('model.param', 'model.bin'):
        if not os.path.exists(os.path.join(out_dir, name)):
            raise FileNotFoundError(f'{name} missing from {out_dir}')
    with open(os.path.join(out_dir, 'uamc_classes.txt'), 'w') as handle:     # without comments: one name per line
        handle.write('\n'.join(class_list(classes_file)) + '\n')
    with open(os.path.join(out_dir, 'detector_params.yaml'), 'w') as handle:
        handle.write(detector_params_text(input_w, input_h))
    record = {'settings': settings, 'yolox_tag': YOLOX_TAG, 'pretrained': PRETRAINED_URL, 'notes': notes or {}}
    with open(os.path.join(out_dir, 'recipe.json'), 'w') as handle:
        json.dump(record, handle, indent=1, sort_keys=True)
    archive = os.path.join(os.path.dirname(os.path.abspath(out_dir)), PACKAGE_NAME + '.zip')
    with zipfile.ZipFile(archive, 'w', zipfile.ZIP_DEFLATED) as bundle:
        for name in PACKAGE_FILES:
            bundle.write(os.path.join(out_dir, name), name)
    return archive


def save_untrained_checkpoint(yolox_dir, exp_file, path, run=run):
    """An untrained model's checkpoint, for the CPU check of the export path (torch in a child process)."""
    code = ('import sys, torch\n'
            f'sys.path.insert(0, {yolox_dir!r})\n'
            'from yolox.exp import get_exp\n'
            f'exp = get_exp({exp_file!r}, None)\n'
            f'torch.save({{"model": exp.get_model().state_dict()}}, {path!r})\n')
    os.makedirs(os.path.dirname(os.path.abspath(path)), exist_ok=True)
    run([sys.executable, '-c', code], cwd=yolox_dir)


def run_pipeline(dataset_root, workdir, out_dir, check_dataset, patch_focus_stem, verify_focus_order, epochs=EPOCHS,
                 batch_size=BATCH_SIZE, input_w=INPUT_W, input_h=INPUT_H, pretrained=True, run=run):
    """The whole recipe, dataset to zip. The Kaggle kernel calls this; the notebook calls the same
    steps one cell at a time. Returns the zip path."""
    report = check_dataset(dataset_root)
    for warning in report['warnings']:
        print('WARNING:', warning)
    classes = read_classes(dataset_root)
    yolox_dir, checkpoint = setup_yolox(workdir, run=run, pretrained=pretrained)
    data_dir = os.path.join(workdir, 'yolox_data')
    link_dataset(dataset_root, data_dir)
    exp_file = os.path.join(workdir, 'uamc_exp.py')
    with open(exp_file, 'w') as handle:
        handle.write(experiment_source(len(classes), data_dir, input_w, input_h, epochs))
    log = os.path.join(workdir, 'train.log')
    train(yolox_dir, exp_file, batch_size, checkpoint, run=run, log=log)
    onnx_path = os.path.join(workdir, 'uamc.onnx')
    export_onnx(yolox_dir, exp_file, pick_checkpoint(yolox_dir), onnx_path, run=run)
    onnx_to_ncnn(onnx_path, out_dir, patch_focus_stem, verify_focus_order, input_w, input_h, run=run)
    settings = {'epochs': epochs, 'batch_size': batch_size, 'input': [input_w, input_h], 'classes': classes,
                'pretrained': bool(pretrained)}
    return package(out_dir, os.path.join(dataset_root, 'classes.txt'), settings, input_w, input_h,
                   notes={'frames': report['frames']})


def expected_rows(input_w=INPUT_W, input_h=INPUT_H):
    """Rows of the raw head output: one per grid cell at strides 8, 16 and 32 (2730 for 416 x 320)."""
    return sum((input_h // stride) * (input_w // stride) for stride in (8, 16, 32))


def run_export_check(classes_file, workdir, out_dir, patch_focus_stem, verify_focus_order, input_w=INPUT_W,
                     input_h=INPUT_H, run=run):
    """The export half of the recipe on an UNTRAINED model, no GPU and no dataset: build the model
    from the experiment file, save a checkpoint, ONNX, pnnx, Focus patch, package. De-risks the
    install and conversion steps before a GPU hour is spent; the model it makes is useless."""
    classes = class_list(classes_file)
    yolox_dir, _ = setup_yolox(workdir, run=run, pretrained=False)
    exp_file = os.path.join(workdir, 'uamc_exp.py')
    with open(exp_file, 'w') as handle:
        handle.write(experiment_source(len(classes), os.path.join(workdir, 'unused_data'), input_w, input_h, 1))
    checkpoint = os.path.join(workdir, 'untrained.pth')
    save_untrained_checkpoint(yolox_dir, exp_file, checkpoint, run=run)
    onnx_path = os.path.join(workdir, 'uamc.onnx')
    export_onnx(yolox_dir, exp_file, checkpoint, onnx_path, run=run)
    onnx_to_ncnn(onnx_path, out_dir, patch_focus_stem, verify_focus_order, input_w, input_h, run=run)
    settings = {'export_check': True, 'input': [input_w, input_h], 'classes': classes}
    return package(out_dir, classes_file, settings, input_w, input_h)


def file_sha256(path):
    digest = hashlib.sha256()
    with open(path, 'rb') as handle:
        for block in iter(lambda: handle.read(1 << 20), b''):
            digest.update(block)
    return digest.hexdigest()
