"""Trains the damage detector. Meant for a computer with a graphics card.

    python -m roadcheck.train United_States Japan India Czech

The test photos are blocks of United States streets that are never trained on. They are only
listed here, and `roadcheck.evaluate` scores the finished detector on them.
"""
import argparse
import random
from pathlib import Path

from roadcheck.fetch import DATA, labelled
from roadcheck.labels import KINDS, NAMES, number, read_labels, split_by_block, yolo_lines

TEST_COUNTRY = 'United_States'


def prepare(countries, seed=0):
    """Write the photo lists the trainer reads. Returns the path of its settings file."""
    lists = {'train': [], 'choose': [], 'test': []}
    for country in countries:
        folder = labelled(country)
        photos = {p.name: p for p in folder.rglob('train/images/*.jpg')}
        for name, photo in photos.items():
            label = photo.parents[1] / 'annotations' / 'xmls' / (photo.stem + '.xml')
            lines = yolo_lines(*read_labels(label.read_text(encoding='utf8')))
            target = photo.parents[1] / 'labels' / (photo.stem + '.txt')
            target.parent.mkdir(exist_ok=True)
            target.write_text('\n'.join(lines))
        train, held = split_by_block(photos)
        if country == TEST_COUNTRY:
            lists['test'] = [photos[n] for n in held]
            train, choose = split_by_block(train, every=8)
            lists['choose'] = [photos[n] for n in choose]
        else:
            train = sorted(photos, key=number)
        lists['train'] += [photos[n] for n in train]
    random.Random(seed).shuffle(lists['train'])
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
    args = parser.parse_args()
    if TEST_COUNTRY not in args.countries:
        parser.error(f'{TEST_COUNTRY} is needed, because the detector is scored on it')
    settings = prepare(args.countries)
    from ultralytics import YOLO
    YOLO(args.start_from).train(data=str(settings), epochs=args.epochs, imgsz=args.size,
                                batch=args.batch, device=args.device, seed=0, patience=15,
                                project=str(Path(DATA) / 'runs'), name='roads')


if __name__ == '__main__':
    main()
