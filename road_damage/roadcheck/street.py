"""Checks the detector on the street photos the map is made from. It was not trained on any of them.

    python -m roadcheck.street page 11617281 10423561 10421577
    python -m roadcheck.street score data/runs/roads/weights/best.pt street_labels.json --confidence 0.3

The first command writes a page for marking damage by hand on photos picked at random. The page
does not show what the detector found, so it cannot sway the person marking. The second command
compares the detector with those marks. Clean stretches are included, which the United States
test photos lack.
"""
import argparse
import json
import random
from pathlib import Path

from roadcheck.detect import finds
from roadcheck.evaluate import report
from roadcheck.fetch import DATA, trip as fetch_trip
from roadcheck.labels import KINDS, NAMES, Box
from roadcheck.rank import piece_of, pieces
from roadcheck.survey import fill, read_trip

PAGE = Path(__file__).with_name('label.html')


def pick(shots, most=100, seed=0):
    """Photos picked at random, each with the number of its 50 m piece of road.

    Photos of one piece look alike, so the score's range has to treat them as a group.
    """
    centres = pieces(shots)
    chosen = random.Random(seed).sample(shots, min(most, len(shots)))
    return [{'name': s.name, 'piece': piece_of(s.road, s.east, s.north, centres)} for s in chosen]


def compare(marked, found, confidence):
    """marked: the photos from the page. found: (width, height, finds) for each of them."""
    pairs = []
    for photo, (width, height, boxes) in zip(marked, found):
        pairs.append((boxes, [Box(kind, left * width, top * height, right * width, bottom * height)
                              for kind, left, top, right, bottom in photo['boxes']]))
    clean = [any(b.confidence >= confidence for b in boxes) for boxes, damage in pairs if not damage]
    return {'scored_on': 'street photos marked by hand',
            **report(pairs, [photo['piece'] for photo in marked], confidence),
            'clean_photos': len(clean), 'clean_photos_with_a_false_alarm': sum(clean)}


def main():
    parser = argparse.ArgumentParser()
    commands = parser.add_subparsers(dest='command', required=True)
    page = commands.add_parser('page')
    page.add_argument('trips', nargs='+')
    page.add_argument('--photos', type=int, default=100)
    check = commands.add_parser('score')
    check.add_argument('weights')
    check.add_argument('labels', type=Path)
    check.add_argument('--confidence', type=float, required=True, help='from roadcheck.evaluate')
    check.add_argument('--size', type=int, default=640)
    check.add_argument('--device', default=None)
    args = parser.parse_args()
    if args.command == 'page':
        shots, origin = [], None
        for number in args.trips:
            more, _, origin = read_trip(fetch_trip(number), origin)
            shots += more
        target = DATA / 'trips' / 'label.html'
        fill(PAGE, {'photos': pick(shots, args.photos), 'kinds': [[k, NAMES[k]] for k in KINDS]}, target)
        print(target)
        return
    marked = json.loads(args.labels.read_text(encoding='utf8'))['photos']
    paths = [DATA / 'trips' / photo['name'] for photo in marked]
    found = finds(args.weights, paths, args.size, args.device, args.confidence)
    print(json.dumps(compare(marked, found, args.confidence), indent=2))


if __name__ == '__main__':
    main()
