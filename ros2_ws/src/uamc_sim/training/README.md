# Detector training (Increment 3, T8c and T8e, decision D5)

What is here, and the exact steps to get a trained detector into the car's stack. Everything runs in the
simulator and on a free GPU (Kaggle from the command line, or Colab by hand); none of it proves anything
about the car's camera and real props (C3 does that).

| File | What it is |
| --- | --- |
| [`../uamc_sim/detector_recipe.py`](../uamc_sim/detector_recipe.py) | **The one training recipe**: YOLOX 0.3.0 install, experiment file (nano, 416 x 320), train, ONNX without decode, pnnx, Focus patch, package. Standard library only. The notebook and the Kaggle kernel both run exactly this text. |
| [`../uamc_sim/kaggle_train.py`](../uamc_sim/kaggle_train.py) | The host side of `scripts/train.sh`: package and upload the dataset, push the kernel, poll, download, unpack. |
| [`../uamc_sim/export_check.py`](../uamc_sim/export_check.py) | `scripts/train.sh export-check`: the export half on an untrained model, on the CPU. |
| [`uamc_yolox_nano.ipynb`](uamc_yolox_nano.ipynb) | The Colab notebook (manual route). |
| [`build_notebook.py`](build_notebook.py) | Generates the notebook from its cell texts and embeds the tested helpers (`dataset_check.py`, `ncnn_focus_patch.py`, `detector_recipe.py`). Edit this, not the `.ipynb`; a test fails if they differ. |

Licence: the default model is YOLOX-nano (Apache-2.0, the Megvii YOLOX project and its COCO-pretrained
weights). The notebook has one cell for Ultralytics YOLO (AGPL-3.0), off by default and marked with the
licence warning; its output layout is not the one the detector decodes (see the cell). The Kaggle route
never uses it. Do not commit datasets, checkpoints or NCNN files: the repository ignores `/datasets/`,
`/models/`, `/uamc_dataset*` and `/uamc_detector_ncnn*`; the default model directory is outside the
repository.

## One-time setup for the Kaggle route (you, about 5 minutes)

1. Create a Kaggle account at <https://www.kaggle.com> and **verify your phone number** (Kaggle gives GPU
   and internet access to verified accounts only; both are needed).
2. <https://www.kaggle.com/settings/api> > *Generate New Token*. Copy it.
3. In WSL, paste it into the file without putting it on a command line or in the repository:

   ```bash
   mkdir -p ~/.kaggle && cat > ~/.kaggle/access_token     # paste, Enter, Ctrl-D
   chmod 600 ~/.kaggle/access_token
   ```

   (`export KAGGLE_API_TOKEN=...` in your shell also works.) `scripts/train.sh` only checks that the file or
   variable exists; the pinned `kaggle` command reads it. Without a token the command stops and prints
   these steps.

Free-tier quota is about 30 GPU hours a week on a T4 (Kaggle's figure changes; check your account page).
Measured: a `--smoke` run (2 epochs, 144 frames) takes about 3 minutes in the kernel (install, train, export, about 3 minutes wall including Kaggle's start) and well under 0.1 GPU hour; the three attempts it took to get it working cost about 11 minutes of session time in total. A full run's time is not measured yet. Kaggle's image runs Python 3.13, so the recipe's package pins depend on the Python version.

## Steps, Kaggle (one command after the setup)

```bash
./scripts/dataset.sh generate ~/uamc-dataset --incremental --sessions 12 --frames-per-session 150 --seed 1
./scripts/train.sh ~/uamc-dataset --incremental
```

`train.sh` does, and tells you each step:

1. zips the dataset (identical content gives an identical zip) and uploads it as the **private** Kaggle
   dataset `<you>/uamc-detector-dataset` (a new version when the content changed; nothing when it did not);
2. pushes a **private** GPU script kernel `<you>/uamc-yolox-nano-<hash>` whose `train.py` is the recipe plus its
   two tested helpers, embedded verbatim (the name carries a hash of dataset, recipe and settings);
3. polls its status every 90 s (a plain loop; stop it with Ctrl-C at any time, the kernel keeps running);
4. downloads the output and unpacks `model.param`, `model.bin`, `uamc_classes.txt`, `detector_params.yaml`
   (paths already filled in) and `recipe.json` into `~/.local/share/uamc/models/uamc_yolox_nano/`
   (`--models-dir` to change);
5. with `--incremental` (or `--install-base`), runs the offline evaluation on the hold-out and writes
   `MODELS_DIR/eval-holdout/table.md`: recall and precision per class and distance band, range error, light
   state, and the plan's targets stated as met or NOT MET.

Useful variations:

| Command | Does |
| --- | --- |
| `./scripts/train.sh ~/uamc-dataset --dry-run` | Prints the plan and whether a credential exists; touches nothing. |
| `./scripts/train.sh ~/uamc-dataset --smoke --incremental` | 2 epochs: tries the whole path on a small dataset first. |
| the same command again | Resumes: re-attaches to a running kernel, or only downloads a finished one. |
| `--retrain` | Runs the kernel again even though it finished. |
| `--epochs N --batch-size N` | The recipe's settings (default 80 and 32). |
| `--no-evaluate` | Stops after unpacking. |

A failed kernel prints the last lines of its log; the full log is in
`~/.local/share/uamc/training/default/output/<kernel>/`. If the kernel cannot reach the internet or the
GPU, check the phone verification and that the kernel's *Session options* in the Kaggle web page show
Internet and a GPU. The `kaggle` command lives in its own virtualenv (`~/.local/share/uamc/kaggle-venv`,
pinned `kaggle==2.2.5` and `six==1.17.0`; the first run creates it).

**Before spending GPU quota,** `./scripts/train.sh export-check ~/uamc-dataset --incremental` builds an
untrained model on the CPU, runs the recipe's install, ONNX, pnnx and Focus-patch steps, checks the output
layout (2730 rows of 5 + classes), loads the result with the car's detector (`detect_image`), and with the
dataset directory also runs one training step and one evaluation forward through YOLOX's own data loader.
It needs about 3 GB of disk (a CPU PyTorch virtualenv, first run only) and about 10 minutes the first time.
What it cannot show: the GPU training itself, Kaggle's own environment.

## Full dataset and verified run (2026-12-13)

- **Dataset `t8-full`** (`~/.local/share/uamc/datasets/t8-full`, not committed): 12 sessions of 150 frames (1800
  frames: 8 train, 2 val and 2 hold-out sessions), `--grounds default,asphalt,slate --skies all --seed 1`, made
  with `./scripts/dataset.sh generate`.
- **Training and evaluation:** the [verified run and hold-out](../../../../docs/wiki/2026-12-13-verified-detector-training.md) met the provisional simulated targets. Its model and evidence are under `~/.local/share/uamc/training/verified-large/`.
- The reusable `scripts/train.sh` does not verify the mounted dataset version. The verified run used a fresh private dataset and a one-off hash guard. The earlier 80-epoch run used the old small dataset.
- Evaluation needs an NCNN build (`UAMC_NCNN_PREFIX=$HOME/.local/opt/ncnn`, see the [perception README](../../uamc_perception/README.md#ncnn)). Run `./scripts/dataset.sh evaluate DATASET --mode model --split holdout --detector-params MODELS_DIR/detector_params.yaml --incremental` as in [Using the files](#using-the-files).

## Steps, Colab (manual)

1. **Generate the dataset** as above, then `(cd ~/uamc-dataset && zip -rq ../uamc_dataset.zip .)`.
   Use at least 3 sessions (whole sessions go to train, validation and hold-out, so at least 6 are better).
2. **Upload and train.** Open the notebook in Colab (*File > Upload notebook*), choose *Runtime > Change
   runtime type > T4 GPU*, run the cells in order, and upload `uamc_dataset.zip` when the second cell asks.
   The settings cell holds `EPOCHS` (80), `BATCH_SIZE` (32) and the input size (416 x 320). Cell 1 stops
   early if the dataset does not match the class list.
3. **Bring the files back.** The last cell downloads `uamc_detector_ncnn.zip`. Unzip it outside the
   repository, for example `~/.local/share/uamc/models/uamc_yolox_nano/`, and edit the three absolute paths
   in `detector_params.yaml`.

## Using the files

```bash
./scripts/test-sim.sh observe --incremental --detector ~/.local/share/uamc/models/uamc_yolox_nano/detector_params.yaml
# or: ros2 launch uamc_bringup practice.launch.py course:=intermediate obstacle:=absent \
#       detector:=true observation:=true detector_params:=PATH/detector_params.yaml
./scripts/dataset.sh evaluate ~/uamc-dataset --mode model --split holdout \
    --detector-params ~/.local/share/uamc/models/uamc_yolox_nano/detector_params.yaml --incremental
```

The class list in the files must be the repository's `uamc_classes.txt`, which the recipe copies from the
dataset; `train.sh` checks that. Compare the table with `--mode oracle`, which uses the labelled boxes as the
detections and shows what the range and light-state steps do on their own.

## Things the export depends on (found in T8a)

- The ONNX is exported **without** decoding (`decode_in_inference = False`): the detector decodes the grid
  and strides itself. The recipe has its own 20-line export script (`EXPORT_SCRIPT`): YOLOX 0.3.0's
  `tools/export_onnx.py` calls `torch.onnx._export`, which current PyTorch has removed, and it hides the
  failure behind a logger decorator that exits 0.
- pnnx writes YOLOX's Focus stem as `Split`, `Tensor.slice` and `Concat` layers; NCNN cannot load
  `Tensor.slice`. `verify_focus_order` proves from pnnx's own `.pnnx.param` that the slices are YOLOX's Focus
  order, and `patch_focus_stem` replaces them with one `YoloV5Focus` layer, which the detector's NCNN backend
  registers. It knows two layouts (the official ONNX's one four-way split, and the nested rows-then-columns
  stem current PyTorch gives) and refuses any other rather than guessing.
- Python packages are pinned (`PIP_PACKAGES`), and YOLOX's `requirements.txt` is not used: it names the
  non-headless OpenCV unpinned, which needs NumPy 2 while YOLOX 0.3.0 needs NumPy 1, and pip backtracks for
  minutes.
- Blob names are `in0` and `out0`; input values are 0-255 BGR with no mean or normalisation; the model
  output must have `(40 x 52 + 20 x 26 + 10 x 13) = 2730` rows of `5 + number of classes` for 416 x 320, or the
  detector reports a shape error.
- Fixed input size: change `INPUT_W`/`INPUT_H` in the notebook and the detector's `input_width`/`input_height`
  together (multiples of 32).

## What the dataset contains, and does not

All nine sign faces have artwork (the organiser's sheet; seven are cut from it, `stop` and `parking` are the
sim's own drawings) and the three-lamp head. The Intermediate scene places `roundabout`, `parking` and `crosswalk`
signs; the generator stands the other six types (`stop` among them) beside real signs. There is no pedestrian or second car (T11),
so `pedestrian` and `obstacle_car` have no examples and are not learned: the dataset check lists them and the
table shows them as absent. Add `--grounds asphalt,slate --skies all` to the generate command for backgrounds
that vary per session (T8d: CC0 asphalt and slate textures, CC0 sky pictures, fetched once into `~/.cache/uamc`).
Sim sign art is the organiser's printed design, not a photograph: a model trained on it still needs real photos
(C3: printed signs photographed from the car) before it is trusted on the car.
