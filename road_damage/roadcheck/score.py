"""Scores a detector: how many labelled defects it finds, and how many of its finds are real."""
import numpy as np

from roadcheck.labels import KINDS


def overlap(a, b):
    """Shared area divided by combined area: 1 for identical boxes, 0 for separate ones."""
    width = min(a.right, b.right) - max(a.left, b.left)
    height = min(a.bottom, b.bottom) - max(a.top, b.top)
    if width <= 0 or height <= 0:
        return 0.0
    shared = width * height
    area = lambda c: (c.right - c.left) * (c.bottom - c.top)
    return shared / (area(a) + area(b) - shared)


def count(found, labelled, min_overlap=0.5):
    """Count correct finds, false alarms and misses in one photo, as a (kinds x 3) array.

    A find is correct if it overlaps a label of the same kind by at least half. Each label
    can be used once, and the most confident finds choose first.
    """
    result = np.zeros((len(KINDS), 3), int)
    free = list(labelled)
    for box in sorted(found, key=lambda b: -b.confidence):
        options = [(overlap(box, other), i) for i, other in enumerate(free) if other.kind == box.kind]
        best, i = max(options, default=(0, None))
        if best >= min_overlap:
            free.pop(i)
            result[KINDS.index(box.kind), 0] += 1
        else:
            result[KINDS.index(box.kind), 1] += 1
    for box in free:
        result[KINDS.index(box.kind), 2] += 1
    return result


def f1(counts):
    """One score from 0 to 1 that is high only when misses and false alarms are both low."""
    correct, false, missed = np.moveaxis(np.asarray(counts, float), -1, 0)
    total = 2 * correct + false + missed
    return np.divide(2 * correct, total, out=np.zeros_like(total), where=total > 0)


def f1_range(counts, blocks, rounds=2000, seed=0):
    """A 95% range for the overall F1.

    Whole groups (`blocks`) are redrawn, not single photos, because photos of one street are
    alike. Redrawing single photos would make the range look narrower than it should be.
    """
    counts, blocks = np.asarray(counts), np.asarray(blocks)
    per_block = np.array([counts[blocks == b].sum(axis=(0, 1)) for b in np.unique(blocks)])
    draws = np.random.default_rng(seed).integers(len(per_block), size=(rounds, len(per_block)))
    return tuple(np.percentile(f1(per_block[draws].sum(axis=1)), [2.5, 97.5]))


def best_confidence(photos, options=np.arange(0.05, 0.75, 0.05)):
    """The confidence cut-off with the best F1. Choose it on training-side photos only.

    photos: a list of (found, labelled) pairs.
    """
    def score(cut):
        return f1(sum(count([b for b in found if b.confidence >= cut], labelled)
                      for found, labelled in photos).sum(axis=0))
    return float(max(options, key=score))
