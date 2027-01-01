import sys
from types import SimpleNamespace

from roadcheck import detect


def test_photos_go_through_a_few_at_a_time_and_none_is_lost(monkeypatch):
    sizes = []

    class Detector:
        def __init__(self, weights):
            pass

        def predict(self, photos, **options):
            sizes.append(len(photos))
            empty = SimpleNamespace(tolist=list)
            return [SimpleNamespace(orig_shape=(1, int(p)), boxes=SimpleNamespace(
                xyxy=empty, cls=empty, conf=empty)) for p in photos]

    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=Detector))
    widths = [width for width, _, _ in detect.finds('best.pt', range(1, 41))]
    assert widths == list(range(1, 41)) and sizes == [16, 16, 8]
