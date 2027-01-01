import json

import numpy as np

from roadcheck import survey
from roadcheck.evaluate import report
from roadcheck.labels import Box
from roadcheck.place import Camera
from roadcheck.survey import build, read_trip, write_page


def save_trip(folder, number, count=40, shift=0.0):
    """A made-up drive north, with a photo about every 11 m."""
    records = [{'sequenceId': str(number), 'sequenceIndex': str(i), 'wayId': '0' if i == 3 else '77',
                'lat': str(33.78 + i * 1e-4 + shift), 'lng': '-84.38', 'heading': '0',
                'shotDate': '2025-11-27 17:38:00.000'} for i in range(count)]
    (folder / str(number)).mkdir()
    (folder / str(number) / 'trip.json').write_text(json.dumps(records))
    return folder / str(number)


def test_two_trips_become_one_ranked_map(tmp_path):
    first, records, origin = read_trip(save_trip(tmp_path, 1))
    second, more, _ = read_trip(save_trip(tmp_path, 2, shift=1e-5), origin)
    assert len(first) == 39                      # the photo without a road is left out
    camera = Camera(1280, 720)
    pothole = Box('D40', 600, 540, 700, 580, 0.8)
    crack = Box('D00', 600, 500, 640, 580, 0.6)
    boxes = {'1/00020.jpg': [pothole], '2/00020.jpg': [pothole], '1/00005.jpg': [crack]}
    photos = [(s, boxes.get(s.name, [])) for s in first + second]
    result = build(photos, {s.name: camera for s in first + second}, {**records, **more}, origin)
    worst, next_one, clear = result['pieces'][:3]
    assert result['photos'] == 78 and result['trips'] == 2
    assert [d['kind'] for d in worst['defects']] == ['pothole']
    assert worst['defects'][0]['trips'] == 2
    assert abs(worst['lat'] - 33.782) < 5e-4
    assert [d['kind'] for d in next_one['defects']] == ['crack along the road']
    assert clear['rank'] is None and clear['score'] == 0
    write_page(result, tmp_path / 'map.html')
    page = (tmp_path / 'map.html').read_text(encoding='utf8')
    assert '/*DATA*/null' not in page and '"trips":2' in page


def test_road_seen_only_from_far_off_is_not_called_clean(tmp_path):
    shots, records, origin = read_trip(save_trip(tmp_path, 1))
    high, level = Camera(1280, 720, tilt=-12), Camera(1280, 720, tilt=-5)
    cameras = {s.name: high if i < 20 else level for i, s in enumerate(shots)}
    crack = Box('D00', 600, 600, 640, 715, 0.6)
    found = build([(s, [crack] if i == 1 else []) for i, s in enumerate(shots)], cameras, records, origin)
    pieces = sorted(found['pieces'], key=lambda p: p['y'])
    assert pieces[0]['defects'] and not pieces[0]['unseen']      # a find counts however far off it is
    assert pieces[1]['unseen'] and pieces[2]['unseen'] and not pieces[-1]['unseen']


def test_the_camera_aim_is_measured_once_and_then_reused(tmp_path, monkeypatch):
    folder, camera, calls = save_trip(tmp_path, 1), Camera(1280, 720), []
    shots, _, _ = read_trip(folder)

    def measure(paths, shots, camera):
        calls.append(paths)
        return [Camera(1280, 720, tilt=-i / 10, turn=2) for i in range(len(shots))]

    monkeypatch.setattr(survey, 'measure', measure)
    first = survey.aimed(folder, shots, camera)
    assert survey.aimed(folder, shots, camera) == first and len(calls) == 1
    assert first[shots[7].name] == Camera(1280, 720, tilt=-0.7, turn=2)
    assert calls[0][7] == tmp_path / shots[7].name


def test_the_page_data_cannot_end_the_script_early(tmp_path):
    write_page({'pieces': '</script><b>'}, tmp_path / 'map.html')
    assert '</script><b>' not in (tmp_path / 'map.html').read_text(encoding='utf8')


def test_report_counts_only_confident_finds():
    label = Box('D40', 0, 0, 10, 10)
    pairs = [([Box('D40', 0, 0, 10, 10, 0.9), Box('D40', 20, 20, 30, 30, 0.2)], [label])] * 400
    groups = [i // 4 for i in range(400)]
    result = report(pairs, groups, 0.5)
    assert result['f1'] == 1.0
    assert result['kinds']['pothole'] == {'found': 400, 'false_alarms': 0, 'missed': 0, 'f1': 1.0}
    assert report(pairs, groups, 0.1)['f1'] == np.float64(2 / 3)
