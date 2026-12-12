# Detector training (Increment 3, T8c, decision D5)

What is here, and the exact steps to get a trained detector into the car's stack. Everything runs in the
simulator and on a free Colab GPU; none of it proves anything about the car's camera and real props
(C3 does that).

| File | What it is |
| --- | --- |
| [`uamc_yolox_nano.ipynb`](uamc_yolox_nano.ipynb) | The Colab notebook: dataset check, YOLOX-nano training, ONNX export, pnnx to NCNN, the Focus patch, a zip of the files the detector loads. |
| [`build_notebook.py`](build_notebook.py) | Generates the notebook from its cell texts and embeds two tested helpers (`uamc_sim/dataset_check.py`, `uamc_sim/ncnn_focus_patch.py`). Edit this, not the `.ipynb`; a test fails if they differ. |

Licence: the default model is YOLOX-nano (Apache-2.0, the Megvii YOLOX project and its COCO-pretrained
weights). The notebook has one cell for Ultralytics YOLO (AGPL-3.0), off by default and marked with the
licence warning; its output layout is not the one the detector decodes (see the cell). Do not commit
datasets, checkpoints or NCNN files: the repository ignores `/datasets/`, `/uamc_dataset*` and
`/uamc_detector_ncnn*`.

## Steps

1. **Generate the dataset** (PC, one Gazebo, about 5 minutes per 600 frames; needs about 2 GB of free
   memory; picks ROS domain 120 unless `--domain` says otherwise, never 97):

   ```bash
   ./scripts/dataset.sh generate ~/uamc-dataset --incremental --sessions 12 --frames-per-session 150 --seed 1
   ./scripts/dataset.sh check ~/uamc-dataset --incremental        # the notebook's own check, locally
   (cd ~/uamc-dataset && zip -rq ../uamc_dataset.zip .)
   ```

   Use at least 3 sessions (whole sessions go to train, validation and hold-out, so at least 6 are better).
   More frames per session cost only time; a few thousand frames is a sensible first training set.

2. **Upload and train.** Open the notebook in Colab (*File > Upload notebook*), choose *Runtime > Change
   runtime type > T4 GPU*, run the cells in order, and upload `uamc_dataset.zip` when the second cell asks.
   The settings cell holds `EPOCHS` (80), `BATCH_SIZE` (32) and the input size (416 x 320). Cell 1 stops
   early if the dataset does not match the class list.

3. **Bring the files back.** The last cell downloads `uamc_detector_ncnn.zip`: `model.param`, `model.bin`,
   `uamc_classes.txt` and a `detector_params.yaml` to fill in. Unzip it somewhere outside the repository,
   for example `~/.local/share/uamc/models/uamc_yolox_nano/`.

4. **Point the detector at it.** Edit the three absolute paths in `detector_params.yaml`. The same file runs
   the node and the evaluation:

   ```bash
   ./scripts/test-sim.sh observe --incremental --detector ~/.local/share/uamc/models/uamc_yolox_nano/detector_params.yaml
   # or: ros2 launch uamc_bringup practice.launch.py course:=intermediate obstacle:=absent \
   #       detector:=true observation:=true detector_params:=PATH/detector_params.yaml
   ```

5. **Run the offline evaluation** on the hold-out the model never saw (the class list in the zip must be
   the repository's `uamc_classes.txt`, which the notebook copies from the dataset):

   ```bash
   ./scripts/dataset.sh evaluate ~/uamc-dataset --mode model --split holdout \
       --detector-params ~/.local/share/uamc/models/uamc_yolox_nano/detector_params.yaml --incremental
   ```

   It writes `eval-model-holdout/table.md` beside the dataset: recall and precision per class and distance
   band, range error, light-state accuracy, and the plan's targets stated as met or NOT MET. Compare it with
   `--mode oracle`, which uses the labelled boxes as the detections and shows what the range and
   light-state steps do on their own.

## Things the export depends on (found in T8a)

- The ONNX is exported **without** `--decode_in_inference`: the detector decodes the grid and strides itself.
- pnnx writes YOLOX's Focus stem as `Split`, four `Tensor.slice`, `Concat`; NCNN cannot load `Tensor.slice`.
  `patch_focus_stem` replaces them with one `YoloV5Focus` layer, which the detector's NCNN backend
  registers. It refuses a `.param` laid out differently rather than guessing.
- Blob names are `in0` and `out0`; input values are 0-255 BGR with no mean or normalisation; the model
  output must have `(40 x 52 + 20 x 26 + 10 x 13) = 2730` rows of `5 + number of classes` for 416 x 320, or the
  detector reports a shape error.
- Fixed input size: change `INPUT_W`/`INPUT_H` in the notebook and the detector's `input_width`/`input_height`
  together (multiples of 32).

## What the dataset contains, and does not

All nine sign faces have artwork (the organiser's sheet; seven are cut from it, `stop` and `parking` are the
sim's own drawings) and the three-lamp head. The Intermediate scene places `stop`, `roundabout` and `parking`
signs; the generator stands the other six types beside real signs. There is no pedestrian or second car (T11),
so `pedestrian` and `obstacle_car` have no examples and are not learned: the dataset check lists them and the
table shows them as absent. Add `--grounds asphalt,slate --skies all` to the generate command for backgrounds
that vary per session (T8d: CC0 asphalt and slate textures, CC0 sky pictures, fetched once into `~/.cache/uamc`).
Sim sign art is the organiser's printed design, not a photograph: a model trained on it still needs real photos
(C3: printed signs photographed from the car) before it is trusted on the car.
