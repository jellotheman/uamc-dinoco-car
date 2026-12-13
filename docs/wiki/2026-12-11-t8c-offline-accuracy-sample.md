# T8c: offline accuracy on a generated sample hold-out (2026-12-11)

> Historical sample. The later [verified full-dataset model and hold-out](2026-12-13-verified-detector-training.md) supersede the training status in this page.

Increment 3 ticket T8c, decision D5. Baseline `6370adc`, commit: `5c582b6` on `increment-3` (not
pushed). **Simulation only. No model trained on our classes exists yet**: these tables measure the pipeline
(generator, evaluation, range and light-state steps) and the COCO smoke model, not a detector accuracy.
Nothing here is evidence about the car's camera or real props (C3).

## What was measured

The generator ([uamc_sim README](../../ros2_ws/src/uamc_sim/README.md#detector-dataset-generator-t8c-sim-only))
rendered 10 sessions of 60 frames of the Intermediate scene (`--seed 1`, 600 frames, about 5 minutes on this
machine), split by whole session: 6 train (360 frames), 2 validation (120), 2 hold-out (120). The hold-out has
43 stop, 41 priority, 51 roundabout, 20 parking signs and 30 signal-head housings (labelled objects). Sign
classes `crosswalk`, `highway_entrance`, `highway_exit`, `one_way` and `no_entry` have no artwork in the
simulator and no pedestrian or second car exists, so those classes have no examples at all. The `priority`
sign is not placed by the scene; the generator spawned one beside a real sign.

![Twelve sample frames with their labels](assets/t8c-sample-frames.jpg)

| Session | Split | Frames | Sun elevation (rad) | Sun strength | Fill light | Exposure (EV) | Bloom | Noise (sigma) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| s00 | train | 60 | 0.92 | 1.07 | 0.03 | +0.00 | 0.58 | 1.0 |
| s01 | train | 60 | 0.19 | 0.93 | 0.37 | +0.13 | 0.25 | 4.1 |
| s02 | train | 60 | 1.28 | 0.92 | 0.02 | +0.23 | 0.03 | 0.8 |
| s03 | train | 60 | 0.84 | 0.66 | 0.14 | -0.27 | 0.20 | 1.0 |
| s04 | train | 60 | 1.06 | 0.95 | 0.02 | +0.68 | 0.14 | 0.0 |
| s05 | train | 60 | 0.35 | 0.71 | 0.29 | +0.13 | 0.15 | 3.6 |
| s06 | val | 60 | 0.36 | 1.08 | 0.65 | -0.85 | 0.35 | 5.0 |
| s07 | val | 60 | 0.80 | 0.71 | 0.32 | +0.67 | 0.55 | 4.3 |
| s08 | holdout | 60 | 1.04 | 0.87 | 0.21 | +0.25 | 0.48 | 4.6 |
| s09 | holdout | 60 | 0.83 | 1.15 | 0.31 | -0.91 | 0.40 | 2.7 |

Evaluation: `./scripts/dataset.sh evaluate DATASET --mode oracle|model --split holdout`, IoU 0.5, bands of
0.25 m around 0.5, 1.0, 1.5 and 2.0 m of true range from the rear axle. Evidence (results files, tables,
generator log, gate logs): `increment-03-evidence/T8c/`.

## Read this first

- **The plan's hold-out targets are not met, and cannot be without a trained model.** Every sign class found
  in at least 90 % of objects at 0.5 to 1.5 m: the COCO smoke model finds 0 % of parking, priority and
  roundabout signs (it has no such class) and 37 % of stop signs. The oracle run finds 100 % by construction
  and says nothing about detection.
- **The light-state target is numerically met in sim** (100 % of 30 housings, with oracle boxes and with the
  COCO model, which finds our housing at 1.0 m and beyond). That is the T8b reader on idealised, saturated
  rendered lamps, with no samples at 0.5 m (the 24 cm housing does not fit in the picture there), no glare,
  no auto-exposure beyond the session's exposure and bloom approximation and no real LEDs. It is a sim
  result, not a prediction for the car.
- The range numbers repeat T8b's: known-size range reads a few centimetres short and the error grows with range
  (about 2 cm at 0.5 m to 8 cm at 2.0 m); a COCO stop-sign box that includes the pole reads 5 to 8 cm
  long instead.

## Oracle boxes (the labelled boxes as detections)


Detections are the labelled boxes (perfect detection): this measures the known-size range and the light-state reader alone. No housing is fully in view at 0.5 m (the 24 cm housing overflows the 480-row image), so that band has no light-state samples.

Distance bands are the object's true range from the rear axle, within 0.25 m of the band centre; a found object is a same-class detection with IoU of at least the threshold.

#### Recall and precision by class and distance

| class | n | recall 0.5 m (n) | recall 1.0 m (n) | recall 1.5 m (n) | recall 2.0 m (n) | recall 0.5-1.5 m | precision |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| parking | 20 | 100% (2) | 100% (7) | 100% (8) | 100% (3) | 100% | 100% |
| priority | 41 | 100% (3) | 100% (10) | 100% (12) | 100% (11) | 100% | 100% |
| roundabout | 51 | 100% (9) | 100% (15) | 100% (19) | 100% (4) | 100% | 100% |
| stop | 43 | 100% (3) | 100% (13) | 100% (11) | 100% (12) | 100% | 100% |
| traffic_light | 30 | - (0) | 100% (12) | 100% (11) | 100% (6) | 100% | 100% |

Precision is found objects over found objects plus false positives, all bands. False positives per band: parking 0/0/0/0, priority 0/0/0/0, roundabout 0/0/0/0, stop 0/0/0/0, traffic_light 0/0/0/0 (bands 0.5/1.0/1.5/2.0 m).

#### Range error of found objects (estimated minus true, cm: mean / mean absolute, n)

| class | 0.5 m | 1.0 m | 1.5 m | 2.0 m |
| --- | ---: | ---: | ---: | ---: |
| parking | -2.8 / 2.8 (2) | -3.7 / 3.7 (7) | -5.7 / 5.7 (8) | -7.9 / 7.9 (3) |
| priority | -2.3 / 2.3 (3) | -3.6 / 3.6 (10) | -6.3 / 6.3 (12) | -8.2 / 8.2 (11) |
| roundabout | -2.5 / 2.5 (9) | -4.0 / 4.0 (15) | -5.8 / 5.8 (19) | -7.3 / 7.3 (4) |
| stop | -1.9 / 1.9 (3) | -4.0 / 4.0 (13) | -6.1 / 6.1 (11) | -7.7 / 7.7 (12) |
| traffic_light | - | -2.8 / 2.8 (12) | -5.2 / 5.2 (11) | -7.4 / 7.4 (6) |

#### Light state (traffic_light, by brightness and hue in the detected housing)

| band | housings | found | correct | unknown | wrong | accuracy of found | accuracy of all |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5 m | 0 | 0 | 0 | 0 | 0 | - | - |
| 1.0 m | 12 | 12 | 12 | 0 | 0 | 100% | 100% |
| 1.5 m | 11 | 11 | 11 | 0 | 0 | 100% | 100% |
| 2.0 m | 6 | 6 | 6 | 0 | 0 | 100% | 100% |
| all | 30 | 30 | 30 | | | 100% | 100% |

#### Provisional hold-out targets (plan T8)

Every sign class found in at least 90% of its objects at 0.5-1.5 m, and light state correct in at least 95% of found housings.

The boxes are the labels, so every object is found by construction and detection cannot be judged here; only the light-state target below is measured, and only for the housings that were labelled.

| target | result | verdict |
| --- | ---: | --- |
| light state | 100% of 30 | met |

Light state: met (detection not judged).

## COCO YOLOX-nano smoke model


The official COCO YOLOX-nano (416 x 416, 80 COCO classes), only its stop_sign mapped onto our stop (its traffic_light already has our name). It was not trained on our classes: this is the smoke path, not an accuracy result. IoU threshold 0.5. Its housing detections feed the light-state reader, which is why that row is met while every sign row is not.

Distance bands are the object's true range from the rear axle, within 0.25 m of the band centre; a found object is a same-class detection with IoU of at least the threshold.

#### Recall and precision by class and distance

| class | n | recall 0.5 m (n) | recall 1.0 m (n) | recall 1.5 m (n) | recall 2.0 m (n) | recall 0.5-1.5 m | precision |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| parking | 20 | 0% (2) | 0% (7) | 0% (8) | 0% (3) | 0% | - |
| priority | 41 | 0% (3) | 0% (10) | 0% (12) | 0% (11) | 0% | - |
| roundabout | 51 | 0% (9) | 0% (15) | 0% (19) | 0% (4) | 0% | - |
| stop | 43 | 100% (3) | 54% (13) | 0% (11) | 0% (12) | 37% | 53% |
| traffic_light | 30 | - (0) | 100% (12) | 100% (11) | 100% (6) | 100% | 30% |

Precision is found objects over found objects plus false positives, all bands. False positives per band: parking 0/0/0/0, priority 0/0/0/0, roundabout 0/0/0/0, stop 4/4/1/0, traffic_light 5/22/24/17 (bands 0.5/1.0/1.5/2.0 m).

Detections of classes with no labelled object here (a model with other classes, such as COCO): wrong by definition and not scored per class: airplane 52, bed 1, bird 4, boat 1, chair 1, clock 3, kite 9, person 15, scissors 1, umbrella 1.

Missed objects that overlapped a different class: parking as kite, stop, traffic_light; priority as traffic_light; roundabout as bird, clock, kite, person, stop, traffic_light; stop as traffic_light.

#### Range error of found objects (estimated minus true, cm: mean / mean absolute, n)

| class | 0.5 m | 1.0 m | 1.5 m | 2.0 m |
| --- | ---: | ---: | ---: | ---: |
| parking | - | - | - | - |
| priority | - | - | - | - |
| roundabout | - | - | - | - |
| stop | +5.3 / 5.3 (3) | +6.0 / 8.0 (7) | - | - |
| traffic_light | - | -3.8 / 3.8 (12) | -5.1 / 5.1 (11) | -4.8 / 4.8 (6) |

#### Light state (traffic_light, by brightness and hue in the detected housing)

| band | housings | found | correct | unknown | wrong | accuracy of found | accuracy of all |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| 0.5 m | 0 | 0 | 0 | 0 | 0 | - | - |
| 1.0 m | 12 | 12 | 12 | 0 | 0 | 100% | 100% |
| 1.5 m | 11 | 11 | 11 | 0 | 0 | 100% | 100% |
| 2.0 m | 6 | 6 | 6 | 0 | 0 | 100% | 100% |
| all | 30 | 30 | 30 | | | 100% | 100% |

#### Provisional hold-out targets (plan T8)

Every sign class found in at least 90% of its objects at 0.5-1.5 m, and light state correct in at least 95% of found housings.

| target | result | verdict |
| --- | ---: | --- |
| parking found at 0.5-1.5 m | 0% of 17 | NOT MET |
| priority found at 0.5-1.5 m | 0% of 25 | NOT MET |
| roundabout found at 0.5-1.5 m | 0% of 43 | NOT MET |
| stop found at 0.5-1.5 m | 37% of 27 | NOT MET |
| light state | 100% of 30 | met |

Overall: targets NOT MET.

At IoU 0.25 instead of 0.5 the COCO model finds stop signs in 41 % of objects at 0.5 to 1.5 m (37 % at 0.5);
the rest is that the model does not see a 6 cm face at 1.5 m and beyond, not box looseness.

## What this does and does not show

**Sim proves:** the labels agree with what the renderer drew (boxes tight on the 6 cm face and the housing,
unit tests against hand-worked pinhole numbers and twelve frames checked by eye above); the generator
randomises sun, fill, exposure, bloom, noise, distance, bearing and lamp state per session and frame and splits
by session; the training notebook's dataset check, Focus patch and builder are tested; the evaluation reuses
`YoloxDetector`, the known-size range and the light-state reader (one decode, one range, one reader) and
produces the table above; the COCO model's failure on our classes is measured, not assumed.
**Needs the car, or a trained model:** any detection accuracy on our classes (the Colab run is the user's);
the five unpainted sign classes, pedestrian and obstacle car (artwork, T11, C3 photos); real lighting, real
LEDs, glare, motion blur and the real camera (C3); the Pi's speed (S3, C5).

**Also open (stage B review S10):** closed-loop detection while the car drives the route. `test-sim.sh observe`
teleports the car to fixed poses and the offline evaluation reads still frames; neither shows a detector keeping
up with the car on the route. It needs a trained model, so T8 stays unticked in the plan. Since the stage B
review (`R3:` commits) a box cut by the top or bottom image edge gets no range and no light read, so the
0.5 m housing row stays empty on purpose, and a light is never read as green from the lamp position alone
(it needs a green hue), which the idealised-lamp 30 of 30 figure above did not exercise.

## T8d update (2026-12-12): all nine sign faces, varied ground and sky

Ticket T8d, baseline `f5c268a`, branch `inc3-t8d` (commit in the decisions log). **Simulation only; still no model
trained on our classes.** What changed in the sample: every sign class now has artwork (the organiser's printed
sheet), and the sessions differ in ground (CC0 asphalt or darkened CC0 slate) and sky (three CC0 pictures: two
indoor halls and a sky with trees). The earlier tables above are the T8c sample and are left as they were.

![One frame from each of six sessions: asphalt and slate grounds under different skies](assets/t8d-backdrop-samples.jpg)

Sample: `generate_dataset --sessions 6 --frames-per-session 24 --seed 1 --grounds asphalt,slate --skies
kloppenheim_06_puresky,abandoned_parking,empty_warehouse_01` (144 frames: 4 train, 1 val, 1 hold-out session;
no frame rejected). The hold-out is a single session, so the tables below use **all 144 frames** (every class has
18 to 73 labelled objects) and say so; they are a pipeline check, not a hold-out accuracy. Evidence:
`increment-03-evidence/T8d/` (`eval-oracle-all`, `eval-coco-all`, `eval-coco-holdout`, logs).

| Evaluation (144 frames, IoU 0.5) | Result |
| --- | --- |
| Oracle boxes: recall, all nine sign classes and the housing | 100% by construction (cannot judge detection) |
| Oracle: range error (known size, estimated minus true) | about -2 cm at 0.5 m to -8 cm at 2.0 m, the same for every class including the portrait highway faces |
| Oracle: light state | 24 of 24 correct (3 housings at 0.5 m now fit and read) |
| COCO smoke model: seven sign classes with no COCO equivalent | 0% at every distance |
| COCO: `stop` (via its `stop_sign`) at 0.5 / 1.0 / 1.5 / 2.0 m | 100% (n=1) / 32% / 0% / 0%; 19% over 0.5 to 1.5 m, precision 7% (17 to 38 false stop boxes per band) |
| COCO: `traffic_light` housing | found 100% at every distance, light state 24 of 24, but 160 false housing boxes (precision 13%) |
| COCO, hold-out session only (14 stop signs) | stop 22% over 0.5 to 1.5 m, housing 100% |

**The plan's sign targets (90% of each class at 0.5 to 1.5 m) are NOT MET, as before, and cannot be met without a
trained model.** The light-state figure is the T8b reader on idealised sim lamps. Compared with the T8c sample, the
COCO stop recall fell (37% to 19%) and its false housing and stop boxes rose: with more sign faces, trees and
buildings in the background, the smoke model fires on more of the picture. That is background clutter doing its
job, not a regression; it is the reason the variety is wanted for training.

**Sim proves:** all nine faces render and are labelled with the one facing and projection rule (R3, unchanged);
labels hold with textured grounds and skies; the generator restarts the simulator per backdrop and records each
asset's source and licence. **Needs the car or a trained model:** any accuracy on our classes (the user's Colab
run); whether the venue's surface, lighting and background look like these (C3); occlusion is still not labelled;
the sky does not light the scene (background picture only).
