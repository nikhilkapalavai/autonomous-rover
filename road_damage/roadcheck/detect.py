"""Runs the trained detector on photos."""
from roadcheck.labels import KINDS, Box


def finds(weights, photos, size=640, device=None, lowest=0.05):
    """Yield (width, height, boxes) for each photo path."""
    from ultralytics import YOLO
    for photo, result in zip(photos, YOLO(weights).predict([str(p) for p in photos], imgsz=size,
                                                           conf=lowest, device=device, stream=True,
                                                           verbose=False)):
        height, width = result.orig_shape
        yield width, height, [Box(KINDS[int(k)], *map(float, xyxy), float(c)) for xyxy, k, c in
                              zip(result.boxes.xyxy.tolist(), result.boxes.cls.tolist(),
                                  result.boxes.conf.tolist())]
