"""The full training in one command, for a computer with a graphics card.

    python -m roadcheck.full

Downloads the labelled photos (2.3 GB), trains, scores the test photos once and packs what is
worth keeping into data/roads.zip. If it is interrupted, run it again and it carries on. Add
`--trial --photos 32 --epochs 1 --size 160 --device cpu --name check` to try every step in a few
minutes without touching the test photos.
"""
import argparse
import json
import zipfile

from roadcheck import evaluate, train
from roadcheck.fetch import DATA

COUNTRIES = ['United_States', 'Japan', 'India', 'Czech']


def pack(run):
    """Zip the detector, its scores and its training record. No photos are included."""
    target = DATA / f'{run.name}.zip'
    keep = [run / 'weights' / 'best.pt', run / 'args.yaml', run / 'results.csv',
            *sorted(run.glob('score_*.json'))]
    with zipfile.ZipFile(target, 'w', zipfile.ZIP_DEFLATED) as archive:
        for path in keep:
            archive.write(path, path.relative_to(run.parent))
    return target


def main():
    parser = argparse.ArgumentParser()
    train.options(parser)
    parser.add_argument('--trial', action='store_true', help='do not touch the test photos')
    args = parser.parse_args()
    if args.photos and not args.trial:
        parser.error('--photos makes a trial, so add --trial to leave the test photos alone')
    run = train.run_training(COUNTRIES, args)
    result = evaluate.score(run / 'weights' / 'best.pt', args.trial, size=args.size, device=args.device)
    print(json.dumps(result, indent=2))
    print('Bring this file back:', pack(run))


if __name__ == '__main__':
    main()
