"""Runs the trained detector on photos."""
from roadcheck.labels import KINDS, Box

AT_ONCE = 16    # photos sent through together; a list given whole would all go through at once


def finds(weights, photos, size=640, device=None, lowest=0.05):
    """Yield (width, height, boxes) for each photo path."""
    from ultralytics import YOLO
    detector, photos = YOLO(weights), [str(p) for p in photos]
    for start in range(0, len(photos), AT_ONCE):
        for result in detector.predict(photos[start:start + AT_ONCE], imgsz=size, conf=lowest,
                                       device=device, verbose=False):
            height, width = result.orig_shape
            yield width, height, [Box(KINDS[int(k)], *map(float, xyxy), float(c)) for xyxy, k, c in
                                  zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                      result.boxes.conf.tolist())]
