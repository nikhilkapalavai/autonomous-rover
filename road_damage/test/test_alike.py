import json

import numpy as np
import pytest

from roadcheck import alike


def made_up_links(count, rng):
    """Random strong and weak matches between photos."""
    pairs = np.sort(rng.integers(count, size=(count, 2)), axis=1)
    pairs = np.unique(pairs[pairs[:, 0] != pairs[:, 1]], axis=0)
    return np.column_stack([pairs, rng.integers(0, 40, len(pairs))])


@pytest.mark.parametrize('seed', range(5))
def test_no_match_is_left_between_training_and_held_out_photos(seed):
    linked = made_up_links(2000, np.random.default_rng(seed))
    linked = linked[linked[:, 2] < 16]
    parts = alike.split(2000, linked, seed=seed)
    side = np.zeros(2000, int)
    side[sum(parts['choose'], [])] = 1
    side[sum(parts['test'], [])] = 2
    side[parts['dropped']] = -1
    sides = side[linked[linked[:, 2] >= alike.MAYBE][:, :2]]
    sides = sides[(sides >= 0).all(axis=1)]
    assert len(sides) and (sides[:, 0] == sides[:, 1]).all()
    assert (side == 2).sum() >= 400                 # no test photo is ever dropped


def test_long_streets_always_train():
    chain = np.column_stack([np.arange(99), np.arange(1, 100), np.full(99, 30)])
    parts = alike.split(400, chain)
    assert min(sum(parts['test'] + parts['choose'], [])) >= 100


def test_the_saved_split_has_every_photo_at_most_once():
    saved = json.loads(alike.SPLIT.read_text())
    numbers = sum(saved['test'] + saved['choose'], []) + saved['dropped']
    assert len(numbers) == len(set(numbers))
    assert len(sum(saved['test'], [])) >= 960


def test_the_same_scene_matches_and_another_does_not(tmp_path):
    cv2 = pytest.importorskip('cv2')
    paths = []
    for scene in range(3):
        rng = np.random.default_rng(scene)
        picture = np.full((700, 700), 128, np.uint8)
        for _ in range(250):
            x, y, w, h = rng.integers([0, 0, 8, 8], [680, 680, 60, 60])
            cv2.rectangle(picture, (int(x), int(y)), (int(x + w), int(y + h)), int(rng.integers(256)), -1)
        for step in (0, 40):                        # the second photo is taken a little further on
            view = cv2.resize(picture[step:640 + step // 2, step:640 + step // 2], (640, 640))
            paths.append(tmp_path / f'{scene}{step}.jpg')
            cv2.imwrite(str(paths[-1]), view)
    found = {(int(i), int(j)) for i, j, n in alike.links(paths, workers=2) if n >= alike.SAME}
    assert found == {(0, 1), (2, 3), (4, 5)}
