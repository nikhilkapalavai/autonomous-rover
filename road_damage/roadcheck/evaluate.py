"""Scores the trained detector on United States streets it has never seen.

    python -m roadcheck.evaluate data/runs/roads/weights/best.pt

The confidence cut-off is chosen on the "choose" photos first. The test photos are then
scored once with that cut-off, and the score is saved in the run's folder. Asking again shows the
saved score. With --trial the test photos are left alone, and the score comes from the "choose"
photos, which makes it a little too good.
"""
import argparse
import json
from pathlib import Path

import numpy as np

from roadcheck.detect import finds
from roadcheck.alike import SPLIT
from roadcheck.fetch import DATA
from roadcheck.labels import KINDS, NAMES, number, read_labels
from roadcheck.score import best_confidence, count, f1, f1_range


def load(part, weights, **options):
    photos = [Path(line) for line in (DATA / f'{part}.txt').read_text().splitlines()]
    pairs = []
    for photo, (_, _, found) in zip(photos, finds(weights, photos, **options)):
        label = photo.parents[1] / 'annotations' / 'xmls' / (photo.stem + '.xml')
        pairs.append((found, read_labels(label.read_text(encoding='utf8'))[2]))
    return photos, pairs


def report(pairs, groups, cut):
    """Scores at one confidence cut-off. `groups` says which photos show the same place."""
    counts = np.array([count([b for b in found if b.confidence >= cut], labelled)
                       for found, labelled in pairs])
    total = counts.sum(axis=0)
    low, high = f1_range(counts, groups)
    return {'photos': len(pairs), 'confidence': round(cut, 2), 'f1': float(f1(total.sum(axis=0))),
            'f1_low': float(low), 'f1_high': float(high),
            'kinds': {NAMES[k]: dict(zip(('found', 'false_alarms', 'missed'), map(int, total[i])),
                                     f1=float(f1(total[i]))) for i, k in enumerate(KINDS)}}


def score(weights, trial=False, **options):
    """The scores of one trained detector, from its saved file if it was scored before."""
    part = 'choose' if trial else 'test'
    saved = Path(weights).parents[1] / f'score_{part}.json'
    if saved.exists():
        print(f'Already scored, showing {saved}')
        return json.loads(saved.read_text())
    photos, pairs = load('choose', weights, **options)
    cut = best_confidence(pairs)
    if not trial:
        photos, pairs = load('test', weights, **options)
    group = {n: i for i, g in enumerate(json.loads(SPLIT.read_text())[part]) for n in g}
    result = {'scored_on': part, 'size': options.get('size'),
              **report(pairs, [group[number(p.name)] for p in photos], cut)}
    saved.write_text(json.dumps(result, indent=2) + '\n')
    return result


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('weights')
    parser.add_argument('--size', type=int, default=640)
    parser.add_argument('--device', default=None)
    parser.add_argument('--trial', action='store_true', help='do not touch the test photos')
    args = parser.parse_args()
    print(json.dumps(score(args.weights, args.trial, size=args.size, device=args.device), indent=2))


if __name__ == '__main__':
    main()
