"""Trains the damage detector. Meant for a computer with a graphics card.

    python -m roadcheck.train United_States Japan India Czech

The test photos are United States streets that are never trained on, listed in split.json (see
`roadcheck.alike`). `roadcheck.evaluate` scores the finished detector on them.
"""
import argparse
import json
import random
from pathlib import Path

from roadcheck.alike import SPLIT
from roadcheck.fetch import DATA, labelled
from roadcheck.labels import KINDS, NAMES, number, read_labels, yolo_lines

TEST_COUNTRY = 'United_States'


def prepare(countries, most=None, seed=0):
    """Write the photo lists the trainer reads. Returns the path of its settings file.

    `most` keeps only that many training photos, picked at random, for a quick trial.
    """
    lists = {'train': [], 'choose': [], 'test': []}
    for country in countries:
        folder = labelled(country)
        photos = {number(p.name): p for p in folder.rglob('train/images/*.jpg')}
        for photo in photos.values():
            label = photo.parents[1] / 'annotations' / 'xmls' / (photo.stem + '.xml')
            lines = yolo_lines(*read_labels(label.read_text(encoding='utf8')))
            target = photo.parents[1] / 'labels' / (photo.stem + '.txt')
            target.parent.mkdir(exist_ok=True)
            target.write_text('\n'.join(lines))
        kept_out = set()
        if country == TEST_COUNTRY:
            saved = json.loads(SPLIT.read_text())
            for part in ('test', 'choose'):
                lists[part] = [photos[n] for group in saved[part] for n in group]
            kept_out = {n for part in ('test', 'choose') for g in saved[part] for n in g}
            kept_out.update(saved['dropped'])
        lists['train'] += [photos[n] for n in sorted(photos) if n not in kept_out]
    random.Random(seed).shuffle(lists['train'])
    lists['train'] = lists['train'][:most]
    for part, items in lists.items():
        (DATA / f'{part}.txt').write_text('\n'.join(p.as_posix() for p in items))
        print(f'{part}: {len(items)} photos')
    settings = DATA / 'roads.yaml'
    names = '\n'.join(f'  {i}: {NAMES[k]}' for i, k in enumerate(KINDS))
    settings.write_text(f'path: {DATA.as_posix()}\ntrain: train.txt\nval: choose.txt\nnames:\n{names}\n')
    return settings


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('countries', nargs='+')
    parser.add_argument('--start-from', default='yolo11s.pt')
    parser.add_argument('--epochs', type=int, default=60)
    parser.add_argument('--size', type=int, default=640)
    parser.add_argument('--batch', type=int, default=16)
    parser.add_argument('--device', default=None, help='0 for the first graphics card, or cpu')
    parser.add_argument('--photos', type=int, help='train on only this many photos, for a trial')
    parser.add_argument('--workers', type=int, default=8, help='programs that load photos')
    parser.add_argument('--name', default='roads', help='folder for this run, under data/runs')
    args = parser.parse_args()
    if TEST_COUNTRY not in args.countries:
        parser.error(f'{TEST_COUNTRY} is needed, because the detector is scored on it')
    settings = prepare(args.countries, args.photos)
    from ultralytics import YOLO
    YOLO(args.start_from).train(data=str(settings), epochs=args.epochs, imgsz=args.size,
                                batch=args.batch, device=args.device, seed=0, patience=15,
                                workers=args.workers,
                                project=str(Path(DATA) / 'runs'), name=args.name)


if __name__ == '__main__':
    main()
