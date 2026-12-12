"""Writes a generated dataset in the formats the training notebook and the offline evaluation read (T8c).

    root/
      classes.txt                  the class list, one name per line, line N is class index N
      camera.json                  intrinsics and the base_link -> optical frame transform (CameraView)
      sessions.json                per session: split, seed, lighting draw, camera effects, lamp plan
      objects.tsv                  one row per labelled object, plus a `-` row per frame with none:
                                   what the offline evaluation reads (ranges, bearings, lamp state)
      images/<split>/<frame>.jpg
      labels/<split>/<frame>.txt   YOLO: `class cx cy w h`, normalised, one line per object
      annotations/instances_<split>.json   COCO, category id = class index (what YOLOX trains from)

One writer, so the formats cannot drift apart: the same `Label` becomes a YOLO line, a COCO
annotation and an objects.tsv row.
"""
import json
import math
from pathlib import Path

import cv2

SPLITS = ('train', 'val', 'holdout')
OBJECT_COLUMNS = ['frame', 'split', 'session', 'class', 'object_id', 'x1', 'y1', 'x2', 'y2', 'range_m',
                  'bearing_rad', 'lamp_state', 'view_distance_m']


def _yolo_span(low, high, size):
    """(centre, width) text of a box edge pair, normalised by `size`. The edges are rounded inwards to
    millionths first and the centre and width derived from them, so a box the labeller clipped to the
    image edge stays inside it (rounding centre and width separately put a box clipped at x = 0 a
    rounding step outside the image: 0.057405 - 0.114811 / 2 < 0, T8g)."""
    a = max(0, math.ceil(round(low / size * 1e6, 3)))
    b = min(1_000_000, math.floor(round(high / size * 1e6, 3)))
    b = max(a, b)
    return f'{(a + b) / 2e6:.7f}', f'{(b - a) / 1e6:.6f}'


class DatasetWriter:
    def __init__(self, root, classes, width, height, jpeg_quality=95):
        self.root = Path(root)
        self.classes = list(classes)
        self.width = width
        self.height = height
        self.jpeg_quality = jpeg_quality
        self._coco = {split: {'images': [], 'annotations': []} for split in SPLITS}
        self._rows = []
        self._annotation_id = 0

    def add_frame(self, split, session, frame, image_bgr, labels, view_distance_m):
        """Save one frame. `view_distance_m` is the distance the frame was set up for (None for a
        background frame); the evaluation bins false positives by it."""
        if split not in SPLITS:
            raise ValueError(f'unknown split {split!r}')
        for label in labels:
            if label.class_name not in self.classes:
                raise ValueError(f"class {label.class_name!r} is not in the class list")
        for folder in ('images', 'labels'):
            (self.root / folder / split).mkdir(parents=True, exist_ok=True)
        cv2.imwrite(str(self.root / 'images' / split / f'{frame}.jpg'), image_bgr,
                    [cv2.IMWRITE_JPEG_QUALITY, self.jpeg_quality])
        lines = []
        coco = self._coco[split]
        image_id = len(coco['images']) + 1
        coco['images'].append({'id': image_id, 'file_name': f'{frame}.jpg', 'width': self.width,
                               'height': self.height})
        distance = '' if view_distance_m is None else f'{view_distance_m:.3f}'
        for label in labels:
            x1, y1, x2, y2 = label.box
            index = self.classes.index(label.class_name)
            (cx, w), (cy, h) = _yolo_span(x1, x2, self.width), _yolo_span(y1, y2, self.height)
            lines.append(f'{index} {cx} {cy} {w} {h}')
            self._annotation_id += 1
            coco['annotations'].append({
                'id': self._annotation_id, 'image_id': image_id, 'category_id': index,
                'bbox': [round(x1, 2), round(y1, 2), round(x2 - x1, 2), round(y2 - y1, 2)],
                'area': round((x2 - x1) * (y2 - y1), 2), 'iscrowd': 0})
            self._rows.append([frame, split, session, label.class_name, label.object_id,
                               f'{x1:.1f}', f'{y1:.1f}', f'{x2:.1f}', f'{y2:.1f}', f'{label.range_m:.4f}',
                               f'{label.bearing_rad:.4f}', label.lamp_state or '', distance])
        if not labels:
            self._rows.append([frame, split, session, '-', '', '', '', '', '', '', '', '', distance])
        (self.root / 'labels' / split / f'{frame}.txt').write_text(
            ''.join(line + '\n' for line in lines))

    def finish(self, camera, sessions):
        """Write the files that describe the whole dataset."""
        self.root.mkdir(parents=True, exist_ok=True)
        (self.root / 'annotations').mkdir(exist_ok=True)
        for split, content in self._coco.items():
            document = {'info': {'description': 'UAMC Increment 3 sim dataset (T8c)'},
                        'categories': [{'id': i, 'name': name} for i, name in enumerate(self.classes)],
                        **content}
            (self.root / 'annotations' / f'instances_{split}.json').write_text(json.dumps(document))
        with open(self.root / 'objects.tsv', 'w') as handle:
            handle.write('\t'.join(OBJECT_COLUMNS) + '\n')
            for row in self._rows:
                handle.write('\t'.join(row) + '\n')
        (self.root / 'classes.txt').write_text(''.join(name + '\n' for name in self.classes))
        (self.root / 'camera.json').write_text(json.dumps(camera, indent=1))
        (self.root / 'sessions.json').write_text(json.dumps(sessions, indent=1))
