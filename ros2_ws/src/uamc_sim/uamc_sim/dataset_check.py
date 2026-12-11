"""A quick look at a generated dataset before training on it (T8c): no GPU, standard library only.

The Colab notebook runs this as its first cell, and the repository tests run the same function on
a dataset the generator wrote, so a dataset that does not load fails in seconds and not after a
runtime has been allocated. It checks the contract the writer promises (`dataset_writer`): the
class list, COCO categories in that order, one image file and one YOLO file per COCO image, and
labels that agree between the two; it reports the objects per split and class, and warns about
classes with no training example and about sessions that appear in more than one split.
"""
import json
from pathlib import Path

SPLITS = ('train', 'val', 'holdout')


def check_dataset(root):
    """Returns {'counts': {split: {class: n}}, 'frames': {split: n}, 'warnings': [..]}; raises
    ValueError on anything that would make training silently wrong."""
    root = Path(root)
    classes = [line.strip() for line in (root / 'classes.txt').read_text().splitlines() if line.strip()]
    counts, frames, warnings, sessions = {}, {}, [], {}
    for split in SPLITS:
        coco = json.loads((root / 'annotations' / f'instances_{split}.json').read_text())
        names = [c['name'] for c in sorted(coco['categories'], key=lambda c: c['id'])]
        if names != classes or [c['id'] for c in sorted(coco['categories'], key=lambda c: c['id'])] \
                != list(range(len(classes))):
            raise ValueError(f'{split}: COCO categories are not the class list in order (id = index)')
        per_image = {}
        for annotation in coco['annotations']:
            per_image.setdefault(annotation['image_id'], []).append(annotation)
        counts[split] = {name: 0 for name in classes}
        frames[split] = len(coco['images'])
        for image in coco['images']:
            stem = Path(image['file_name']).stem
            if not (root / 'images' / split / image['file_name']).is_file():
                raise ValueError(f'{split}: image file {image["file_name"]} is missing')
            sessions.setdefault(stem.split('_')[0], set()).add(split)
            lines = [l.split() for l in (root / 'labels' / split / f'{stem}.txt').read_text().splitlines() if l.strip()]
            boxes = per_image.get(image['id'], [])
            if len(lines) != len(boxes):
                raise ValueError(f'{split}/{stem}: {len(lines)} YOLO lines but {len(boxes)} COCO boxes')
            for fields, box in zip(lines, boxes):
                index, cx, cy, w, h = int(fields[0]), *(float(v) for v in fields[1:5])
                if index != box['category_id'] or not (0 <= index < len(classes)):
                    raise ValueError(f'{split}/{stem}: class index {index} disagrees with COCO or the class list')
                if not (0 <= cx - w / 2 and cx + w / 2 <= 1.0001 and 0 <= cy - h / 2 and cy + h / 2 <= 1.0001
                        and w > 0 and h > 0):
                    raise ValueError(f'{split}/{stem}: a box lies outside the image')
                bx, by, bw, bh = box['bbox']
                if abs(bw - w * image['width']) > 0.5 or abs(bh - h * image['height']) > 0.5:
                    raise ValueError(f'{split}/{stem}: YOLO and COCO box sizes disagree')
                counts[split][classes[index]] += 1
    shared = sorted(s for s, where in sessions.items() if len(where) > 1)
    if shared:
        raise ValueError(f'sessions in more than one split: {shared} (the split is by whole sessions)')
    missing = [n for n, c in counts['train'].items() if c == 0]
    if missing:
        warnings.append('no training example of: ' + ', '.join(missing) +
                        ' (the model cannot learn them; the class stays in the list)')
    return {'counts': counts, 'frames': frames, 'warnings': warnings}
