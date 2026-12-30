"""Reads the road-damage labels and splits the photos into training and test sets."""
import re
import xml.etree.ElementTree as ET
from dataclasses import dataclass

KINDS = ['D00', 'D10', 'D20', 'D40']
NAMES = {'D00': 'crack along the road', 'D10': 'crack across the road',
         'D20': 'crocodile cracking', 'D40': 'pothole'}


@dataclass(frozen=True)
class Box:
    kind: str
    left: float
    top: float
    right: float
    bottom: float
    confidence: float = 1.0


def read_labels(text):
    """Return (width, height, boxes) from one label file. Other damage kinds are left out."""
    root = ET.fromstring(text)
    width, height = (int(float(root.findtext(f'size/{side}'))) for side in ('width', 'height'))
    boxes = []
    for item in root.iter('object'):
        kind = item.findtext('name', '').strip()
        if kind not in KINDS:
            continue
        x = sorted(float(item.findtext(f'bndbox/{k}')) for k in ('xmin', 'xmax'))
        y = sorted(float(item.findtext(f'bndbox/{k}')) for k in ('ymin', 'ymax'))
        box = Box(kind, max(x[0], 0), max(y[0], 0), min(x[1], width), min(y[1], height))
        if box.right > box.left and box.bottom > box.top:
            boxes.append(box)
    return width, height, boxes


def yolo_lines(width, height, boxes):
    """The same boxes in the text form the detector trains on: centre and size, from 0 to 1."""
    return [f'{KINDS.index(b.kind)} {(b.left + b.right) / 2 / width:.6f} '
            f'{(b.top + b.bottom) / 2 / height:.6f} {(b.right - b.left) / width:.6f} '
            f'{(b.bottom - b.top) / height:.6f}' for b in boxes]


def number(name):
    """The number at the end of a photo's name: United_States_000123.jpg gives 123."""
    return int(re.findall(r'\d+', name)[-1])


def split_by_block(names, block=100, every=5, gap=3):
    """Split photos into training and test sets in blocks of neighbouring numbers.

    Neighbouring photos can show the same stretch of road. A random split would put
    near-copies on both sides and make the test score look better than it is, so whole
    blocks go to one side, and `gap` training photos next to each test block are dropped.
    """
    train, test = [], []
    for name in sorted(names, key=number):
        n = number(name)
        if (n // block) % every == every - 1:
            test.append(name)
        elif all((m // block) % every != every - 1 for m in (n - gap, n + gap)):
            train.append(name)
    return train, test


def block_of(name, block=100):
    return number(name) // block
