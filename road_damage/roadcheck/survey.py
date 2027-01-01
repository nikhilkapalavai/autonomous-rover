"""Turns street photos with GPS into a map of road pieces ranked by repair priority.

    python -m roadcheck.survey data/runs/roads/weights/best.pt 11617281 10423561 --confidence 0.3
"""
import argparse
import json
from dataclasses import replace
from pathlib import Path

from roadcheck.aim import measure
from roadcheck.fetch import DATA, trip as fetch_trip
from roadcheck.labels import NAMES
from roadcheck.merge import certainty, merge
from roadcheck.place import Camera, Shot, distance_ahead, to_degrees, to_metres, while_moving
from roadcheck.rank import amounts, piece_of, pieces, rank, steadiness

PAGE = Path(__file__).with_name('map.html')
# A phone tilted up sees the road only from far off. Photos that saw none of it nearer than this had
# no finds at all (0 of 32), where other trips on the same road did (21 of 64).
CLOSE = 7.0         # metres


def read_trip(folder, origin=None):
    """Return (shots, records by name, origin) for one downloaded trip."""
    records = json.loads((Path(folder) / 'trip.json').read_text())
    where = [(float(r['lat']), float(r['lng'])) for r in records]
    origin = origin or where[0]
    shots, by_name = [], {}
    for record, (lat, lng) in zip(records, where):
        if record['wayId'] in (None, '', '0'):
            continue                             # the GPS point could not be tied to a road
        name = f"{record['sequenceId']}/{int(record['sequenceIndex']):05d}.jpg"
        shots.append(Shot(name, str(record['sequenceId']), record['wayId'],
                          *to_metres(lat, lng, origin), float(record['heading'])))
        by_name[name] = record
    return while_moving(shots), by_name, origin


def aimed(folder, shots, camera):
    """The camera of each photo by name. Measuring takes minutes, so it is saved with the trip."""
    saved = folder / 'aim.json'
    known = json.loads(saved.read_text()) if saved.exists() else {}
    if not all(shot.name in known for shot in shots):
        found = measure([folder.parent / shot.name for shot in shots], shots, camera)
        known = {shot.name: [c.tilt, c.turn] for shot, c in zip(shots, found)}
        saved.write_text(json.dumps(known))
    return {s.name: replace(camera, tilt=known[s.name][0], turn=known[s.name][1]) for s in shots}


def build(photos, cameras, records, origin):
    """photos: a list of (shot, finds). Returns everything the map page shows."""
    shots = [shot for shot, _ in photos]
    defects = merge(photos, cameras)
    centres = pieces(shots)
    table = amounts(defects, centres)
    order, scores = rank(table)
    steady = steadiness(table)
    looked = {piece_of(s.road, s.east, s.north, centres) for s in shots
              if distance_ahead(cameras[s.name].height, cameras[s.name]) <= CLOSE}
    members = {}
    for defect in defects:
        i = piece_of(defect.road, defect.east, defect.north, centres)
        members.setdefault(i, []).append(defect)

    def describe(defect):
        shot, box = max(defect.finds, key=lambda f: f[2])[4:]
        camera = cameras[shot.name]
        return {'kind': NAMES[defect.kind], 'sure': round(certainty(defect), 2),
                'photos': len(defect.photos), 'chances': defect.chances, 'trips': len(defect.trips),
                'photo': shot.name, 'taken': records[shot.name]['shotDate'][:10],
                'box': [round(v, 4) for v in (box.left / camera.width, box.top / camera.height,
                                              box.right / camera.width, box.bottom / camera.height)]}

    listed = []
    for place, i in enumerate(order, 1):
        road, east, north = centres[i]
        lat, lng = to_degrees(east, north, origin)
        listed.append({'rank': place if scores[i] > 0 else None, 'score': round(float(scores[i]), 2),
                       'steady': round(float(steady[i]), 2), 'x': round(east, 1), 'y': round(north, 1),
                       'lat': round(lat, 6), 'lng': round(lng, 6), 'road': road,
                       'unseen': i not in looked and i not in members,
                       'defects': sorted(map(describe, members.get(i, [])), key=lambda d: -d['sure'])})
    lines = {}
    for shot in shots:
        lines.setdefault(shot.trip, []).append([round(shot.east, 1), round(shot.north, 1)])
    return {'photos': len(shots), 'trips': len(lines), 'lines': list(lines.values()), 'pieces': listed}


def fill(page, content, target):
    """Write a copy of a page with its data put in."""
    # "</" is broken up so nothing in the data can end the script element early
    data = json.dumps(content, separators=(',', ':')).replace('</', '<\\/')
    target.write_text(page.read_text(encoding='utf8').replace('/*DATA*/null', data), encoding='utf8')


def write_page(result, target):
    fill(PAGE, result, target)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('weights')
    parser.add_argument('trips', nargs='+')
    parser.add_argument('--confidence', type=float, required=True, help='from roadcheck.evaluate')
    parser.add_argument('--size', type=int, default=640)
    parser.add_argument('--device', default=None)
    args = parser.parse_args()
    from roadcheck.detect import finds
    photos, cameras, records, origin = [], {}, {}, None
    for number in args.trips:
        folder = fetch_trip(number)
        shots, by_name, origin = read_trip(folder, origin)
        records.update(by_name)
        paths = [folder.parent / shot.name for shot in shots]
        for shot, (width, height, boxes) in zip(shots, finds(args.weights, paths, args.size,
                                                             args.device, args.confidence)):
            photos.append((shot, boxes))
        cameras.update(aimed(folder, shots, Camera(width, height)))
    write_page(build(photos, cameras, records, origin), DATA / 'trips' / 'map.html')
    print(DATA / 'trips' / 'map.html')


if __name__ == '__main__':
    main()
