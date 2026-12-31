"""Measures which way a phone was pointing in the car, from the photos themselves.

When a car drives straight, everything in view spreads out from the one spot it is heading for.
On a flat road that spot is on the horizon. Where it sits in the picture gives the camera's
tilt and turn, which nobody records.
"""
import math
from concurrent.futures import ThreadPoolExecutor
from dataclasses import replace

import numpy as np

FEWEST = 15         # matching points needed to trust a pair of photos


def heading_spot(first, second, camera):
    """The (column, row) the car is driving towards, from two photos in a row, or None."""
    import cv2
    sift, ends = cv2.SIFT_create(nfeatures=4000), []
    for path in (first, second):
        grey = cv2.resize(cv2.imread(str(path), cv2.IMREAD_GRAYSCALE), (camera.width, camera.height))
        ends.append(sift.detectAndCompute(grey, None))
    if any(what is None or len(what) < FEWEST for _, what in ends):
        return None
    pairs = cv2.BFMatcher(cv2.NORM_L2).knnMatch(ends[0][1], ends[1][1], k=2)
    good = [p[0] for p in pairs if len(p) == 2 and p[0].distance < 0.75 * p[1].distance]
    if len(good) < FEWEST:
        return None
    a = np.float32([ends[0][0][m.queryIdx].pt for m in good])
    b = np.float32([ends[1][0][m.trainIdx].pt for m in good])
    moved = np.linalg.norm(a - b, axis=1) > 3        # reflections and dirt on the glass stay put
    a, b = a[moved], b[moved]
    if len(a) < FEWEST:
        return None
    lens = np.array([[camera.focal, 0, camera.width / 2], [0, camera.focal, camera.height / 2], [0, 0, 1]])
    try:
        essential, agree = cv2.findEssentialMat(a, b, lens, cv2.USAC_MAGSAC, 0.999, 1.5)
    except cv2.error:                                # OpenCV's solver fails on a few rare pairs
        return None
    if essential is None or essential.shape != (3, 3) or (agree > 0).sum() < FEWEST:
        return None
    _, rotation, shift, _ = cv2.recoverPose(essential, a, b, lens, mask=agree)
    turned = math.degrees(math.acos(np.clip((np.trace(rotation) - 1) / 2, -1, 1)))
    ahead = (-rotation.T @ shift).ravel()
    if turned > 4 or ahead[2] < 0.8:                 # turning, or no believable forward motion
        return None
    return tuple(camera.focal * ahead[:2] / ahead[2] + (camera.width / 2, camera.height / 2))


def aims(camera, spots, nearest=9):
    """One camera per photo, with its tilt and turn. `spots` has a heading spot or None per photo.

    A phone can slip in its holder, so each photo uses the median of its nearest usable spots.
    """
    usable = np.array([i for i, spot in enumerate(spots) if spot is not None])
    if len(usable) < nearest:
        raise ValueError(f'Only {len(usable)} usable pairs of photos, too few to measure the camera')
    where = np.array([spots[i] for i in usable])
    cameras = []
    for i in range(len(spots)):
        close = np.argsort(np.abs(usable - i), kind='stable')[:nearest]
        column, row = np.median(where[close], axis=0)
        cameras.append(replace(camera,
                               turn=math.degrees(math.atan((camera.width / 2 - column) / camera.focal)),
                               tilt=math.degrees(math.atan((camera.height / 2 - row) / camera.focal))))
    return cameras


def measure(paths, shots, camera, workers=6):
    """The camera of every photo of one trip. Photos taken around bends are not used."""
    def spot(i):
        bend = (shots[i + 1].heading - shots[i].heading + 180) % 360 - 180
        return heading_spot(paths[i], paths[i + 1], camera) if abs(bend) < 5 else None

    with ThreadPoolExecutor(workers) as pool:
        return aims(camera, [*pool.map(spot, range(len(shots) - 1)), None])
