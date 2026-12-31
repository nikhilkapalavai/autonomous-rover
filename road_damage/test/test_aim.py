import numpy as np
import pytest

from roadcheck.aim import aims, heading_spot
from roadcheck.place import Camera

LEVEL = Camera(1280, 720)


def test_the_aim_follows_a_phone_that_slips():
    rng = np.random.default_rng(0)
    before, after = Camera(1280, 720, tilt=-9, turn=4), Camera(1280, 720, tilt=-5, turn=4)
    spots = [(c.straight_ahead + rng.normal(0, 8), c.horizon + rng.normal(0, 8))
             for c in [before] * 40 + [after] * 40]
    for i in rng.choice(80, 30, replace=False):
        spots[i] = None                                     # bends and blurred photos
    spots[10], spots[60] = (900, 100), (100, 700)           # two bad measurements
    cameras = aims(LEVEL, spots)
    assert len(cameras) == 80
    assert all(abs(c.tilt + 9) < 0.6 and abs(c.turn - 4) < 0.6 for c in cameras[:35])
    assert all(abs(c.tilt + 5) < 0.6 and abs(c.turn - 4) < 0.6 for c in cameras[45:])


def test_too_few_measurements_is_an_error_not_a_guess():
    with pytest.raises(ValueError, match='too few'):
        aims(LEVEL, [(640, 400)] * 8 + [None] * 50)


@pytest.mark.parametrize('tilt, turn', [(-9.0, 4.0), (3.0, -2.0)])
def test_tilt_and_turn_are_found_from_two_pictures(tmp_path, tilt, turn):
    cv2 = pytest.importorskip('cv2')
    camera, rng = Camera(1280, 720, tilt=tilt, turn=turn), np.random.default_rng(1)
    a, b = np.radians([tilt, turn])
    pitch = np.array([[1, 0, 0], [0, np.cos(a), -np.sin(a)], [0, np.sin(a), np.cos(a)]])
    yaw = np.array([[np.cos(b), 0, -np.sin(b)], [0, 1, 0], [np.sin(b), 0, np.cos(b)]])
    places = np.column_stack([rng.uniform(-25, 25, 500), rng.uniform(-14, 1.3, 500), rng.uniform(18, 70, 500)])
    looks = [cv2.GaussianBlur(rng.integers(0, 256, (24, 24), dtype=np.uint8), (0, 0), 1.2) for _ in places]
    paths = []
    for moved in (0, 6):
        picture = np.full((720, 1280), 128, np.uint8)
        for k in np.argsort(-places[:, 2]):                 # far things first
            x, y, z = pitch @ yaw @ (places[k] - [0, 0, moved])
            size = int(camera.focal * 1.5 / z)
            left, top = int(640 + camera.focal * x / z) - size // 2, int(360 + camera.focal * y / z) - size // 2
            if 0 <= left < 1280 - size and 0 <= top < 720 - size:
                picture[top:top + size, left:left + size] = cv2.resize(looks[k], (size, size))
        paths.append(tmp_path / f'{moved}.png')
        cv2.imwrite(str(paths[-1]), picture)
    column, row = heading_spot(*paths, LEVEL)
    assert abs(row - camera.horizon) < 12 and abs(column - camera.straight_ahead) < 12
