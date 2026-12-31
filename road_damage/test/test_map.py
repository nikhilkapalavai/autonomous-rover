import math

import numpy as np
import pytest

from roadcheck.labels import Box
from roadcheck.merge import certainty, merge
from roadcheck.place import (Camera, Shot, on_ground, on_map, to_degrees, to_metres, while_moving)
from roadcheck.rank import WEIGHTS, amounts, pieces, rank, steadiness

CAMERA = Camera(1920, 1080)


def drive(trip, heading=0.0, shift=(0.0, 0.0), start=0, count=10, gap=6.0, road='main'):
    """Photos from a straight drive. `shift` is that trip's GPS error."""
    a = math.radians(heading)
    return [Shot(f'{trip}-{i}', trip, road, start + i * gap * math.sin(a) + shift[0],
                 i * gap * math.cos(a) + shift[1], heading) for i in range(count)]


def seen(kind, east, north, shot, camera=CAMERA, shift=(0.0, 0.0), size=0.8, confidence=0.7):
    """The box a flat square defect makes in a photo, or None if it is out of view."""
    a = math.radians(shot.heading)
    x, y = east - (shot.east - shift[0]), north - (shot.north - shift[1])
    ahead = x * math.sin(a) + y * math.cos(a)
    right = x * math.cos(a) - y * math.sin(a)
    if not 4 <= ahead <= 15 or abs(right) > 5:
        return None
    row = lambda d: camera.horizon + camera.focal * camera.above_road / d
    column = lambda r: camera.straight_ahead + camera.focal * r / ahead
    return Box(kind, column(right - size / 2), row(ahead + size), column(right + size / 2),
               row(ahead), confidence)


def look(shots, defects, **options):
    return [(s, [b for d in defects if (b := seen(*d, s, **options))]) for s in shots]


def join(photos, camera=CAMERA):
    return merge(photos, {shot.name: camera for shot, _ in photos})


def test_degrees_and_metres_agree():
    origin = (33.78, -84.38)
    east, north = to_metres(33.79, -84.37, origin)
    assert north == pytest.approx(1112, abs=1) and east == pytest.approx(924, abs=1)
    assert to_degrees(east, north, origin) == pytest.approx((33.79, -84.37))


@pytest.mark.parametrize('heading', [0, 90, 200, 315])
def test_a_box_leads_back_to_the_right_spot(heading):
    shot = Shot('a', 't', 'main', 5, 7, heading)
    a = math.radians(heading)
    east = 5 + 9 * math.sin(a) + 1.5 * math.cos(a)
    north = 7 + 9 * math.cos(a) - 1.5 * math.sin(a)
    box = seen('D40', east, north, shot)
    ahead, right, area = on_ground(box, CAMERA)
    assert (ahead, right) == pytest.approx((9, 1.5))
    assert area == pytest.approx(0.64, rel=0.01)
    assert on_map(ahead, right, shot) == pytest.approx((east, north))


def test_a_box_above_the_horizon_is_not_on_the_road():
    assert on_ground(Box('D40', 0, 100, 50, 200), CAMERA) is None
    assert on_ground(Box('D20', 900, 100, 1200, 700), CAMERA) is None      # a tree reaching the ground


def test_a_measured_tilt_and_turn_put_a_spot_where_it_is():
    camera = Camera(1280, 720, tilt=-9.6, turn=3.8)
    shot = Shot('a', 't', 'main', 0, 0, 0)
    box = seen('D40', 2, 10, shot, camera=camera)
    ahead, right, _ = on_ground(box, camera)
    assert ahead == pytest.approx(10) and right == pytest.approx(2)
    level = on_ground(box, Camera(1280, 720))
    assert level is None or abs(level[0] - 10) > 4      # treating it as level is badly wrong


def test_two_degrees_of_unknown_tilt_moves_a_spot_at_10_m_by_under_4_m():
    for tilt in (-2, 2):
        box = seen('D40', 0, 10, Shot('a', 't', 'main', 0, 0, 0), camera=Camera(1920, 1080, tilt=tilt))
        assert abs(on_ground(box, CAMERA)[0] - 10) < 4


def test_one_defect_in_many_photos_is_counted_once():
    [defect] = join(look(drive('a'), [('D40', 1, 30)]))
    assert (defect.east, defect.north) == pytest.approx((1, 30), abs=0.1)
    assert len(defect.photos) == 2 and defect.chances == 2


def test_two_trips_with_gps_error_agree_on_one_defect():
    photos = (look(drive('a', shift=(2, 1)), [('D40', 1, 30)], shift=(2, 1))
              + look(drive('b', shift=(-2, -1)), [('D40', 1, 30)], shift=(-2, -1)))
    [defect] = join(photos)
    assert defect.trips == {'a', 'b'}
    assert math.hypot(defect.east - 1, defect.north - 30) < 0.5      # the errors cancel out


def test_two_defects_in_one_photo_stay_two():
    defects = join(look(drive('a'), [('D40', -1.5, 30), ('D40', 1.5, 30)]))
    assert len(defects) == 2
    assert sorted(round(d.east, 1) for d in defects) == [-1.5, 1.5]


def test_different_kinds_and_opposite_directions_are_not_joined():
    there = look(drive('a'), [('D40', 0, 30), ('D00', 0, 30)])
    back = [(Shot(s.name, 'b', 'main', 0, 60 - s.north, 180), []) for s in drive('b')]
    back = look([s for s, _ in back], [('D40', 0, 30)])
    assert len(join(there + back)) == 3


def test_a_find_that_other_photos_do_not_confirm_is_less_certain():
    shots = [Shot(f'a-{i}', 'a', 'main', 0, i * 3.0, 0) for i in range(10)]
    photos = look(shots, [('D40', 0, 25)])
    steady = join(photos)[0]
    first = next(i for i, (_, boxes) in enumerate(photos) if boxes)
    lonely = join([(s, b if i == first else []) for i, (s, b) in enumerate(photos)])[0]
    assert steady.chances == lonely.chances >= 3
    assert certainty(lonely) < 0.7 * certainty(steady)


def test_photos_taken_while_stopped_are_dropped():
    shots = [Shot(f'{i}', 'a', 'main', 0, n, 0) for i, n in enumerate([0, 5, 5.2, 5.4, 5.5, 12])]
    assert [s.name for s in while_moving(shots)] == ['0', '1', '5']


def test_worst_piece_comes_first():
    shots = drive('a', count=60)
    photos = look(shots, [('D40', 0, 210), ('D20', 1, 215), ('D00', 0, 30)])
    defects = join(photos)
    centres = pieces(shots)
    table = amounts(defects, centres)
    order, scores = rank(table)
    assert abs(centres[order[0]][2] - 212) <= 30
    assert scores[order[0]] > 3 * scores[order[1]] > 0
    assert scores[order[2]] == 0
    kept = steadiness(table, top=1)
    assert kept[order[0]] == 1 and kept.sum() == 1


def test_close_calls_are_reported_as_unsteady():
    kinds = list(WEIGHTS)
    table = np.zeros((2, 4))
    table[0, kinds.index('D40')], table[1, kinds.index('D20')] = 1.0, 1.5       # a tie
    kept = steadiness(table, top=1)
    assert 0.3 < kept[0] < 0.7 and kept.sum() == pytest.approx(1)
