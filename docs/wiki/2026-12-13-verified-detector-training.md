# Verified detector training and hold-out, 2026-12-13

Checkpoint `6ae8d78` on `inc3-stage-c`. This is an offline simulation result.
The model and dataset are local artifacts and are not committed.

The [Kaggle run](https://www.kaggle.com/code/sreerambiju/uamc-nano-verified-c07ee1b2655d) trained YOLOX-nano for 80 epochs at 416 × 320, batch 32, on `t8-full`. Its 12 generated sessions contain 1,200 training, 300 validation and 300 hold-out frames, split by session. The dataset archive SHA-256 is `c07ee1b2655d6c702a994b286723ec4488683c314dc137c502c981c3871db1ec`. The kernel log records SHA-256 verification of all 3,608 expected files before training. The package recipe independently records the three frame counts. Best validation AP was 0.8714. The NCNN model was evaluated on all 300 hold-out frames using the incremental build and `UAMC_NCNN_PREFIX=~/.local/opt/ncnn`.

The previous `uamc-yolox-nano-81789ede01` run trained for 80 epochs on the older 96/24/24-frame dataset, despite the intended larger upload. Its AP 0.576 and its subsequent hold-out table belong to that earlier model. The existing `scripts/train.sh` reuses a dataset name and does not verify the mounted dataset identity. The verified run used a new private dataset and a one-off file-hash guard in its generated kernel. That guard has not been incorporated into the reusable training script.

Local evidence is under `~/.local/share/uamc/training/verified-large/`: `identity.json`, `kernel/`, `output/` (run log, train log and model archive), `model/` (unpacked NCNN model), and `eval-holdout/` (results and table). The dataset is `~/.local/share/uamc/datasets/t8-full/`.

The hold-out targets are met. T8 still requires closed-loop detection while driving, and T12 still requires an Intermediate run with the T7/T8 detectors. The T12 runs recorded so far use the truth observer. The dataset has no pedestrian or obstacle-car examples, and this evaluation does not establish real-camera accuracy or Pi throughput. C3 and C5 remain open.

# Offline accuracy: verified Kaggle YOLOX-nano

Distance bands are the object's true range from the rear axle, within 0.25 m of the band centre; a found object is a same-class detection with IoU of at least the threshold.

## Recall and precision by class and distance

| class | n | recall 0.5 m (n) | recall 1.0 m (n) | recall 1.5 m (n) | recall 2.0 m (n) | recall 0.5-1.5 m | precision |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| crosswalk | 120 | 94% (18) | 100% (33) | 100% (40) | 100% (16) | 99% | 98% |
| highway_entrance | 39 | 100% (7) | 100% (11) | 100% (10) | 100% (6) | 100% | 95% |
| highway_exit | 28 | 100% (6) | 100% (6) | 100% (8) | 100% (2) | 100% | 100% |
| no_entry | 33 | 100% (5) | 100% (6) | 100% (13) | 100% (7) | 100% | 100% |
| one_way | 37 | 100% (3) | 100% (11) | 100% (11) | 100% (10) | 100% | 95% |
| parking | 63 | 100% (7) | 100% (16) | 100% (16) | 100% (16) | 100% | 98% |
| priority | 50 | 89% (9) | 100% (17) | 100% (11) | 100% (9) | 97% | 100% |
| roundabout | 145 | 100% (7) | 100% (38) | 94% (52) | 100% (27) | 97% | 94% |
| stop | 54 | 100% (3) | 100% (16) | 100% (13) | 71% (17) | 100% | 94% |
| traffic_light | 82 | 100% (9) | 100% (22) | 100% (28) | 100% (15) | 100% | 99% |

Precision is found objects over found objects plus false positives, all bands. False positives per band: crosswalk 0/1/0/1, highway_entrance 0/0/0/0, highway_exit 0/0/0/0, no_entry 0/0/0/0, one_way 0/1/0/0, parking 0/1/0/0, priority 0/0/0/0, roundabout 3/0/0/2, stop 1/0/2/0, traffic_light 0/0/0/0 (bands 0.5/1.0/1.5/2.0 m).

Missed objects that overlapped a different class: priority as highway_entrance, roundabout; roundabout as one_way; stop as priority.

## Range error of found objects (estimated minus true, cm: mean / mean absolute, n)

| class | 0.5 m | 1.0 m | 1.5 m | 2.0 m |
| --- | ---: | ---: | ---: | ---: |
| crosswalk | -0.9 / 1.0 (17) | -2.2 / 2.4 (33) | -6.1 / 6.4 (40) | -2.5 / 4.2 (16) |
| highway_entrance | -1.2 / 1.3 (7) | -2.2 / 2.3 (11) | -2.4 / 2.4 (10) | -4.3 / 5.1 (6) |
| highway_exit | -1.2 / 1.2 (6) | -2.6 / 2.6 (6) | -2.2 / 2.2 (8) | -6.6 / 6.6 (2) |
| no_entry | -0.6 / 0.6 (5) | -2.1 / 2.1 (6) | -2.9 / 4.2 (13) | -1.1 / 3.5 (7) |
| one_way | -1.3 / 1.3 (3) | -1.9 / 1.9 (11) | -3.0 / 3.3 (11) | -3.7 / 4.6 (10) |
| parking | -1.7 / 1.8 (7) | -3.3 / 3.3 (16) | -3.9 / 4.0 (16) | -5.3 / 6.0 (16) |
| priority | -1.1 / 1.1 (8) | -1.8 / 2.2 (17) | -5.1 / 5.1 (11) | -5.1 / 5.2 (9) |
| roundabout | -1.5 / 1.5 (7) | -3.0 / 3.6 (38) | -3.6 / 4.1 (49) | -5.2 / 5.3 (27) |
| stop | -1.2 / 1.2 (3) | -3.3 / 3.5 (16) | -3.7 / 4.0 (13) | -5.2 / 8.0 (12) |
| traffic_light | -1.1 / 1.1 (9) | -2.4 / 2.5 (22) | -3.5 / 3.7 (28) | -7.0 / 7.3 (15) |

## Light state (traffic_light, by brightness and hue in the detected housing)

| band | housings | found | correct | unknown | wrong | accuracy of found | accuracy of all |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5 m | 9 | 9 | 9 | 0 | 0 | 100% | 100% |
| 1.0 m | 22 | 22 | 22 | 0 | 0 | 100% | 100% |
| 1.5 m | 28 | 28 | 27 | 1 | 0 | 96% | 96% |
| 2.0 m | 15 | 15 | 14 | 1 | 0 | 93% | 93% |
| all | 82 | 82 | 79 | | | 96% | 96% |

## Provisional hold-out targets (plan T8)

Every sign class found in at least 90% of its objects at 0.5-1.5 m, and light state correct in at least 95% of found housings.

| target | result | verdict |
| --- | ---: | --- |
| crosswalk found at 0.5-1.5 m | 99% of 91 | met |
| highway_entrance found at 0.5-1.5 m | 100% of 28 | met |
| highway_exit found at 0.5-1.5 m | 100% of 20 | met |
| no_entry found at 0.5-1.5 m | 100% of 24 | met |
| one_way found at 0.5-1.5 m | 100% of 25 | met |
| parking found at 0.5-1.5 m | 100% of 39 | met |
| priority found at 0.5-1.5 m | 97% of 37 | met |
| roundabout found at 0.5-1.5 m | 97% of 97 | met |
| stop found at 0.5-1.5 m | 100% of 32 | met |
| light state | 96% of 82 | met |

Overall: all targets met.
