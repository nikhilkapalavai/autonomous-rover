"""Finds photos that show the same place, so none of them can sit in both training and test.

    python -m roadcheck.alike        # rewrites split.json; takes about 20 minutes on a laptop

The United States photos are frames from Street View drives whose numbers were shuffled, so
the numbers say nothing about which photos belong together. The photos themselves are compared:
distinctive points (SIFT) are matched between two photos, and places that agree on one change
of viewpoint are counted. The result is saved in split.json, so everyone gets the same split.
"""
import json
import random
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import numpy as np
from scipy.sparse import coo_matrix
from scipy.sparse.csgraph import connected_components

SPLIT = Path(__file__).with_name('split.json')
SAME = 12           # matching places that put two photos in one group
MAYBE = 8           # enough to keep a photo out of training if the other one is held out
LARGEST = 50        # bigger groups always train, so no single street rules the test score
WORDS = 64


def points(path):
    """The distinctive points of one photo and their descriptions."""
    import cv2
    grey = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
    grey = cv2.resize(grey, (640, 640))
    area = np.full(grey.shape, 255, np.uint8)
    area[600:] = 0                              # the Google mark at the bottom is in every photo
    where, what = cv2.SIFT_create(nfeatures=500).detectAndCompute(grey, area)
    if what is None:
        return np.zeros((0, 2), np.float32), np.zeros((0, 128), np.uint8)
    what = np.sqrt(what / (what.sum(axis=1, keepdims=True) + 1e-6)) * 512
    return np.float32([p.pt for p in where]), np.clip(what, 0, 255).astype(np.uint8)


def summary(what, words):
    """One vector for a whole photo (VLAD), for quickly finding photos worth comparing."""
    what = what.astype(np.float32)
    total = np.zeros_like(words)
    if len(what):
        distance = (what ** 2).sum(1)[:, None] - 2 * what @ words.T + (words ** 2).sum(1)
        nearest = distance.argmin(axis=1)
        np.add.at(total, nearest, what - words[nearest])
        total /= np.linalg.norm(total, axis=1, keepdims=True) + 1e-6
    return total.ravel() / (np.linalg.norm(total) + 1e-6)


def thumbnail(path):
    import cv2
    grey = cv2.imread(str(path), cv2.IMREAD_REDUCED_GRAYSCALE_4)
    small = cv2.resize(grey, (24, 24), interpolation=cv2.INTER_AREA).astype(np.float32).ravel()
    small -= small.mean()
    return small / (np.linalg.norm(small) + 1e-6)


def agreeing(a, b):
    """How many places in two photos match and agree on one change of viewpoint.

    Places are counted, not points: a wrong match often pulls many points onto one small spot.
    """
    import cv2
    (where_a, what_a), (where_b, what_b) = a, b
    if min(len(where_a), len(where_b)) < 12:
        return 0
    nearest = cv2.BFMatcher(cv2.NORM_L2).knnMatch(what_a.astype(np.float32),
                                                  what_b.astype(np.float32), k=2)
    good = [m for m, second in nearest if m.distance < 0.75 * second.distance]
    if len(good) < MAYBE:
        return 0
    ends = where_a[[m.queryIdx for m in good]], where_b[[m.trainIdx for m in good]]
    _, agree = cv2.findHomography(*ends, cv2.RANSAC, 6.0, maxIters=500)
    if agree is None:
        return 0
    return min(len(np.unique(end[agree.ravel() > 0] // 8, axis=0)) for end in ends)


def links(paths, workers=10):
    """Compare each photo with the 50 most promising others. Returns rows of (i, j, places)."""
    import cv2
    cv2.setNumThreads(1)
    with ThreadPoolExecutor(workers) as pool:
        found = list(pool.map(points, paths))
        rng = np.random.default_rng(0)
        sample = np.concatenate([w[rng.permutation(len(w))[:12]] for _, w in found])
        words = cv2.kmeans(sample.astype(np.float32), min(WORDS, len(sample)), None, (3, 15, 1e-3), 1,
                           cv2.KMEANS_PP_CENTERS)[2]
        pairs = set()
        for vectors, most in ((np.stack([summary(w, words) for _, w in found]), 40),
                              (np.stack(list(pool.map(thumbnail, paths))), 10)):
            alike = vectors @ vectors.T
            np.fill_diagonal(alike, -2)
            most = min(most, len(paths) - 1)
            for i, others in enumerate(np.argpartition(-alike, most - 1, axis=1)[:, :most]):
                pairs.update((min(i, j), max(i, j)) for j in others.tolist())
        pairs = sorted(pairs)
        counts = list(pool.map(lambda p: agreeing(found[p[0]], found[p[1]]), pairs))
    return np.column_stack([np.array(pairs), counts])


def split(count, linked, test=0.2, choose=0.1, seed=0):
    """Hold out whole groups of photos. Returns groups for test and choose, and photos to drop."""
    strong = linked[linked[:, 2] >= SAME]
    graph = coo_matrix((np.ones(len(strong)), strong[:, :2].T), (count, count))
    label = connected_components(graph, directed=False)[1]
    groups = [np.flatnonzero(label == k).tolist() for k in range(label.max() + 1)]
    random.Random(seed).shuffle(groups)
    parts, waiting = {}, iter([g for g in groups if len(g) <= LARGEST])
    for part, share in (('test', test), ('choose', choose)):
        parts[part] = []
        while sum(map(len, parts[part])) < share * count:
            parts[part].append(next(waiting))
    side = np.zeros(count, int)
    for mark, part in enumerate(('choose', 'test'), 1):
        side[[i for g in parts[part] for i in g]] = mark
    dropped = set()
    for i, j, _ in linked[linked[:, 2] >= MAYBE]:
        if side[i] != side[j]:                  # drop the one that matters less: train, then choose
            dropped.add(int(i if side[i] < side[j] else j))
    parts['choose'] = [kept for g in parts['choose'] if (kept := [i for i in g if i not in dropped])]
    return {**parts, 'dropped': sorted(dropped)}


def main():
    from roadcheck.fetch import labelled
    from roadcheck.labels import number
    paths = sorted(labelled('United_States').rglob('train/images/*.jpg'), key=lambda p: number(p.name))
    numbers = [number(p.name) for p in paths]
    parts = split(len(paths), links(paths))
    saved = {part: [[numbers[i] for i in g] for g in parts[part]] for part in ('test', 'choose')}
    saved['dropped'] = [numbers[i] for i in parts['dropped']]
    SPLIT.write_text(json.dumps(saved) + '\n')
    print({part: sum(map(len, saved[part])) for part in ('test', 'choose')}, 'dropped', len(saved['dropped']))


if __name__ == '__main__':
    main()
