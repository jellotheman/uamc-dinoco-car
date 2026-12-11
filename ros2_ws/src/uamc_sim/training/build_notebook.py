#!/usr/bin/env python3
"""Builds uamc_yolox_nano.ipynb, the Colab training notebook (Increment 3, T8c, D5).

The notebook is generated so its two repository helpers (the dataset check and the NCNN Focus
patch, both unit-tested in uamc_sim) are embedded from their source files and cannot drift from the
tested code. Run `python3 build_notebook.py` from this directory after changing either helper or a
cell below; a test fails if the committed notebook differs from this output.
"""
import inspect
import json
from pathlib import Path
import sys

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE.parent))

from uamc_sim import dataset_check, ncnn_focus_patch  # noqa: E402

INPUT_W, INPUT_H = 416, 320


def md(text):
    return {'cell_type': 'markdown', 'metadata': {}, 'source': text.strip('\n').splitlines(keepends=True)}


def code(text):
    return {'cell_type': 'code', 'metadata': {}, 'execution_count': None, 'outputs': [],
            'source': text.strip('\n').splitlines(keepends=True)}


def module_source(module):
    """The module's text without its docstring-free header imports kept: embedded as one cell."""
    return inspect.getsource(module)


CELLS = [
    md('''
# UAMC detector: train YOLOX-nano on the simulator dataset and export NCNN

Increment 3, ticket T8c (decision D5). This notebook trains the small detector the car runs on its Pi
(YOLOX-nano, **Apache-2.0**, the Megvii YOLOX project) on the dataset `generate_dataset` made from the
Gazebo scene, then exports the NCNN files the repository's `object_detector` loads.

**What you do** (the full steps, with the commands for the other side, are in
`ros2_ws/src/uamc_sim/training/README.md` of the repository):

1. On the PC: generate the dataset and zip it (`uamc_dataset.zip`).
2. Colab: *Runtime > Change runtime type > a GPU*, upload the zip (or put it in Google Drive), run the
   cells top to bottom. Training takes roughly 20 to 60 minutes on a free GPU for the default settings.
3. Download `uamc_detector_ncnn.zip` from the last cell, unzip it on the PC and point the detector at the
   files (`model_param`, `model_bin`, `class_names_file`, input 416 x 320), then run the offline
   evaluation on the hold-out.

**Honest limits.** The simulator draws only some of the nine sign faces and no pedestrian or second car, so
classes without examples are not learned (the dataset check lists them). A model trained only on
rendered frames will not meet the plan's hold-out targets on real props: the real-photo set from the car
(C3) is what the plan relies on. Nothing here has been run on a GPU by the repository's authors yet; the
dataset check and the NCNN patch below are tested, the training and export commands follow the YOLOX
project's documented usage and may need a version pin if Colab's Python has moved on.
'''),
    code(f'''
# ---- Settings ----------------------------------------------------------------------------------
DATASET_ZIP = "/content/uamc_dataset.zip"   # upload here, or give a path under /content/drive/MyDrive
INPUT_W, INPUT_H = {INPUT_W}, {INPUT_H}              # the car's detector input; multiples of 32
EPOCHS = 80
BATCH_SIZE = 32
YOLOX_TAG = "0.3.0"                          # the pinned YOLOX release
USE_ULTRALYTICS = False                      # AGPL-3.0: leave False unless you have read the licence cell
'''),
    code('''
# ---- Runtime, and the dataset ------------------------------------------------------------------
import os, subprocess, zipfile
print(subprocess.run(["nvidia-smi", "-L"], capture_output=True, text=True).stdout or
      "NO GPU: Runtime > Change runtime type, then run again")
if not os.path.exists(DATASET_ZIP):
    try:
        from google.colab import files
        print("Choose uamc_dataset.zip (or set DATASET_ZIP to a Drive path and mount Drive first)")
        DATASET_ZIP = "/content/" + next(iter(files.upload()))
    except ImportError:
        pass
assert os.path.exists(DATASET_ZIP), f"{DATASET_ZIP} not found: upload the zip or set DATASET_ZIP to its Drive path"
DATA = "/content/uamc_dataset"
with zipfile.ZipFile(DATASET_ZIP) as z:
    z.extractall(DATA)
# `zip -r` of the generator's output directory may add one folder level: find classes.txt.
for root, _, names in os.walk(DATA):
    if "classes.txt" in names and "annotations" in os.listdir(root):
        DATA = root
        break
print("dataset at", DATA)
'''),
    md('''
## 1. Check the dataset (no GPU needed)

The same function the repository tests run on a dataset the generator wrote. It stops here, before any
training time is spent, if the class list, the COCO annotations, the YOLO label files or the split by
session do not agree.
'''),
    code('# ---- repository helper, embedded: uamc_sim/dataset_check.py ----\n' + module_source(dataset_check)),
    code('''
report = check_dataset(DATA)
for split in ("train", "val", "holdout"):
    print(split, report["frames"][split], "frames", {k: v for k, v in report["counts"][split].items() if v})
for warning in report["warnings"]:
    print("WARNING:", warning)
CLASSES = open(f"{DATA}/classes.txt").read().split()
print(len(CLASSES), "classes, index = line number:", CLASSES)
'''),
    md('''
## 2. Install YOLOX (Apache-2.0) and fetch the COCO-pretrained YOLOX-nano

Pretrained weights make a small dataset train in minutes instead of hours; the head is replaced for our
classes automatically. The weights and the code are Apache-2.0.
'''),
    code('''
%cd /content
!git clone --depth 1 --branch {YOLOX_TAG} https://github.com/Megvii-BaseDetection/YOLOX.git
%cd /content/YOLOX
!pip install -q -r requirements.txt onnx pnnx
!pip install -q -v -e . --no-build-isolation
# YOLOX 0.3.0 predates NumPy 2: if the import below fails on `np.float`, run: !pip install "numpy<2"
!wget -q -nc https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/yolox_nano.pth -P /content
import yolox; print("YOLOX", yolox.__version__)
'''.replace('{YOLOX_TAG}', '$YOLOX_TAG')),
    md('''
## 3. The experiment file

YOLOX reads COCO-style datasets: `data_dir/annotations/instances_<split>.json` with images in
`data_dir/train2017` and `val2017`. The generator already wrote the annotations; the images are linked
into those names. The category id equals the class index in `classes.txt`, and `num_classes` is the length
of that list, so a model trained here and the repository's class list agree by construction.
'''),
    code('''
import os
os.makedirs("/content/yolox_data", exist_ok=True)
for link, target in (("train2017", "images/train"), ("val2017", "images/val"), ("annotations", "annotations")):
    path = f"/content/yolox_data/{link}"
    if not os.path.lexists(path):
        os.symlink(f"{DATA}/{target}", path)

exp = f"""
import os
from yolox.exp import Exp as MyExp

class Exp(MyExp):
    def __init__(self):
        super().__init__()
        # YOLOX-nano: depth 0.33, width 0.25, depthwise convolutions (see exps/default/yolox_nano.py)
        self.depth, self.width = 0.33, 0.25
        self.num_classes = {len(CLASSES)}
        self.data_dir = "/content/yolox_data"
        self.train_ann, self.val_ann = "instances_train.json", "instances_val.json"
        self.input_size = ({INPUT_H}, {INPUT_W})      # (height, width): the car's detector input
        self.test_size = ({INPUT_H}, {INPUT_W})
        self.random_size = (8, 14)                    # multi-scale training, in steps of 32 px
        self.mosaic_scale, self.mosaic_prob = (0.5, 1.5), 0.5
        self.enable_mixup = False
        self.max_epoch = {EPOCHS}
        self.warmup_epochs, self.no_aug_epochs = 3, 10
        self.eval_interval = 5
        self.exp_name = "uamc_yolox_nano"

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
"""
open("/content/uamc_exp.py", "w").write(exp)
print(exp[:200], "...")
'''),
    md('''
## 4. Train

`-o` occupies GPU memory up front, `--fp16` halves it. If it runs out of memory lower `BATCH_SIZE`.
Checkpoints go to `/content/YOLOX/YOLOX_outputs/uamc_yolox_nano/`; `best_ckpt.pth` is the best on the
validation split. Training itself is Colab-GPU-only: it was not run when this notebook was written.
'''),
    code('''
!cd /content/YOLOX && python tools/train.py -f /content/uamc_exp.py -d 1 -b $BATCH_SIZE --fp16 -o -c /content/yolox_nano.pth
'''),
    code('''
# Validation-split numbers (COCO AP) of the best checkpoint. The hold-out is for the repository's own
# offline evaluation, which scores the detections the way the car uses them; keep it out of this loop.
!cd /content/YOLOX && python tools/eval.py -f /content/uamc_exp.py -c YOLOX_outputs/uamc_yolox_nano/best_ckpt.pth -b 16 -d 1 --conf 0.01 --fp16
'''),
    md('''
## 5. Export ONNX, convert to NCNN, patch the Focus stem

Three details the repository's detector depends on, found when the COCO smoke model was converted (T8a):

- **No decode in the graph.** `export_onnx.py` is run *without* `--decode_in_inference`, so the output is the
  raw head, one row per grid cell (`[dx, dy, log w, log h, objectness, class scores...]`) for strides 8, 16
  and 32. The repository's `decode_yolox` does the grid and stride arithmetic; a model that already decoded
  its boxes would be decoded twice.
- **Input name and size.** The export is `1 x 3 x 320 x 416` with blob names `in0` / `out0` from pnnx. The
  detector's parameters must say `input_width: 416`, `input_height: 320`, `input_name: in0`,
  `output_name: out0`; the detector refuses a model whose output does not match (2730 rows for 416 x 320).
- **The Focus stem.** pnnx writes YOLOX's Focus layer as `Split`, four `Tensor.slice` and `Concat`, which
  NCNN cannot load. The cell below replaces those six lines by one `YoloV5Focus` layer (the one the YOLOX and
  YOLOv5 NCNN examples use), which the detector's NCNN backend registers. It is the same edit that was done
  by hand for the COCO model; it refuses a `.param` laid out differently rather than guessing.

Input values stay 0 to 255 in BGR order, with no mean or normalisation (what YOLOX trains on); do not set
`rgb_input`, `mean` or `norm` in the detector parameters.
'''),
    code('''
# ---- ONNX ----
!cd /content/YOLOX && python tools/export_onnx.py --output-name /content/uamc.onnx -f /content/uamc_exp.py -c YOLOX_outputs/uamc_yolox_nano/best_ckpt.pth --opset 11 --no-onnxsim
import onnx
model = onnx.load("/content/uamc.onnx")
print("input", [d.dim_value for d in model.graph.input[0].type.tensor_type.shape.dim],
      "output", [d.dim_value for d in model.graph.output[0].type.tensor_type.shape.dim])
'''),
    code('''
# ---- pnnx -> NCNN (if `pnnx` is not found after the pip install, take the prebuilt binary of the release
# the repository used, 20261020, from https://github.com/pnnx/pnnx/releases and put it on the PATH) (fp32: the Pi runs it as exported; try fp16 later against the same hold-out) ----
!cd /content && pnnx uamc.onnx inputshape=[1,3,$INPUT_H,$INPUT_W] fp16=0
'''),
    code('# ---- repository helper, embedded: uamc_sim/ncnn_focus_patch.py ----\n' + module_source(ncnn_focus_patch)),
    code('''
text = open("/content/uamc.ncnn.param").read()
patched = patch_focus_stem(text)
assert patched != text or "YoloV5Focus" in text, "nothing to patch and not patched: check the pnnx output"
assert "Tensor.slice" not in patched, "a Tensor.slice layer is left: NCNN cannot load this model"
open("/content/model.param", "w").write(patched)
!cp /content/uamc.ncnn.bin /content/model.bin
print(patched.splitlines()[:5])
'''),
    md('''
## 6. Collect the files and download

The zip holds what the detector needs and a ready-made parameter file. On the PC, give the detector
absolute paths (`detector_params:=` in the practice launch, or `object_detector --ros-args --params-file`).
'''),
    code('''
import shutil, zipfile, textwrap
os.makedirs("/content/out", exist_ok=True)
shutil.copy("/content/model.param", "/content/out/model.param")
shutil.copy("/content/model.bin", "/content/out/model.bin")
shutil.copy(f"{DATA}/classes.txt", "/content/out/uamc_classes.txt")
open("/content/out/detector_params.yaml", "w").write(textwrap.dedent(f"""\\
    # Fill in the three absolute paths where you unzipped this.
    object_detector:
      ros__parameters:
        model_param: /ABSOLUTE/PATH/model.param
        model_bin: /ABSOLUTE/PATH/model.bin
        class_names_file: /ABSOLUTE/PATH/uamc_classes.txt
        input_name: in0
        output_name: out0
        input_width: {INPUT_W}
        input_height: {INPUT_H}
        rgb_input: false
        score_threshold: 0.4
    """))
with zipfile.ZipFile("/content/uamc_detector_ncnn.zip", "w", zipfile.ZIP_DEFLATED) as z:
    for name in os.listdir("/content/out"):
        z.write(f"/content/out/{name}", name)
print(os.listdir("/content/out"))
try:
    from google.colab import files
    files.download("/content/uamc_detector_ncnn.zip")
except ImportError:
    print("Not on Colab: the zip is at /content/uamc_detector_ncnn.zip")
'''),
    md('''
## Optional: Ultralytics YOLO (AGPL-3.0), off by default

**Licence warning.** Ultralytics' YOLO code and its weights are AGPL-3.0. Using them to build the detector
would oblige the team to publish the whole repository and the trained weights under the AGPL, and that
cannot be undone (decision D5, question Q2). That is why YOLOX-nano is the default. Run the cell below only
if the team has decided the obligation is acceptable for a throw-away experiment, and do not commit or
publish what it makes.

**Compatibility warning.** An Ultralytics NCNN export has a different output layout (boxes already
decoded, no objectness column). The repository's detector decodes the YOLOX layout only, so the files this
cell writes cannot be loaded by it until a second decode is added to `detection_core`. It is here so the
comparison can be made, not as a second path.
'''),
    code('''
if USE_ULTRALYTICS:
    !pip install -q ultralytics
    from ultralytics import YOLO
    with open("/content/uamc_ultralytics.yaml", "w") as f:
        f.write(f"path: {DATA}\\ntrain: images/train\\nval: images/val\\nnames:\\n" +
                "".join(f"  {i}: {n}\\n" for i, n in enumerate(CLASSES)))
    model = YOLO("yolo11n.pt")
    model.train(data="/content/uamc_ultralytics.yaml", imgsz=[INPUT_H, INPUT_W], epochs=EPOCHS, batch=BATCH_SIZE)
    model.export(format="ncnn", imgsz=[INPUT_H, INPUT_W])
else:
    print("Ultralytics (AGPL-3.0) is off. Set USE_ULTRALYTICS = True in the settings cell to run this.")
'''),
]


def build():
    cells = []
    for number, cell in enumerate(CELLS):
        cells.append({'id': f'uamc-{number:02d}', **cell})
    return {'cells': cells,
            'metadata': {'colab': {'provenance': [], 'gpuType': 'T4'},
                         'kernelspec': {'display_name': 'Python 3', 'name': 'python3'},
                         'language_info': {'name': 'python'}, 'accelerator': 'GPU'},
            'nbformat': 4, 'nbformat_minor': 5}


if __name__ == '__main__':
    target = HERE / 'uamc_yolox_nano.ipynb'
    target.write_text(json.dumps(build(), indent=1) + '\n')
    print('wrote', target)
