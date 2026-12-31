import json
import sys
import zipfile
from types import SimpleNamespace

import pytest

from roadcheck import evaluate, full, train


class FakeYOLO:
    """Stands in for the trainer: stops halfway through the first time it is used."""
    calls = []

    def __init__(self, weights):
        self.weights = weights

    def train(self, resume=False, project=None, name=None, **options):
        FakeYOLO.calls.append((self.weights, resume))
        if not resume:
            folder = FakeYOLO.runs / name / 'weights'
            folder.mkdir(parents=True)
            (folder / 'last.pt').touch()
            raise KeyboardInterrupt


def test_an_interrupted_run_carries_on_and_a_finished_one_is_left_alone(tmp_path, monkeypatch):
    monkeypatch.setitem(sys.modules, 'ultralytics', SimpleNamespace(YOLO=FakeYOLO))
    FakeYOLO.calls, FakeYOLO.runs, run = [], tmp_path, tmp_path / 'roads'
    with pytest.raises(KeyboardInterrupt):
        train.fit(run, 'roads.yaml', 'start.pt', epochs=60)
    for _ in range(2):
        train.fit(run, 'roads.yaml', 'start.pt', epochs=60)
    assert FakeYOLO.calls == [('start.pt', False), (str(run / 'weights' / 'last.pt'), True)]


def test_training_stops_without_a_graphics_card(monkeypatch):
    cuda = SimpleNamespace(is_available=lambda: False)
    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace(cuda=cuda, __version__='2'))
    with pytest.raises(SystemExit, match='graphics card'):
        train.need_graphics_card()


def test_training_stops_if_pytorch_is_too_new_for_the_card(monkeypatch):
    def ones(*size, device):
        raise RuntimeError('no kernel image')

    cuda = SimpleNamespace(is_available=lambda: True, get_device_name=lambda i: 'Tesla P100')
    monkeypatch.setitem(sys.modules, 'torch', SimpleNamespace(cuda=cuda, ones=ones))
    with pytest.raises(SystemExit, match='another one'):
        train.need_graphics_card()


def test_the_test_photos_are_scored_only_once(tmp_path, monkeypatch):
    split = tmp_path / 'split.json'
    split.write_text(json.dumps({'test': [[1]], 'choose': [[2]], 'dropped': []}))
    weights = tmp_path / 'run' / 'weights' / 'best.pt'
    weights.parent.mkdir(parents=True)
    weights.touch()
    asked = []

    def load(part, weights, **options):
        asked.append(part)
        return [tmp_path / f"US_{ {'test': 1, 'choose': 2}[part] }.jpg"], [([], [])]

    monkeypatch.setattr(evaluate, 'SPLIT', split)
    monkeypatch.setattr(evaluate, 'load', load)
    assert evaluate.score(weights, trial=True)['scored_on'] == 'choose' and asked == ['choose']
    first = evaluate.score(weights)
    assert first['scored_on'] == 'test' and asked == ['choose', 'choose', 'test']
    assert evaluate.score(weights) == first and len(asked) == 3


def test_the_file_to_bring_back_has_the_detector_and_its_scores(tmp_path, monkeypatch):
    monkeypatch.setattr(full, 'DATA', tmp_path)
    run = tmp_path / 'runs' / 'roads'
    (run / 'weights').mkdir(parents=True)
    for name in ('weights/best.pt', 'weights/last.pt', 'args.yaml', 'results.csv', 'score_test.json', 'photo.jpg'):
        (run / name).touch()
    with zipfile.ZipFile(full.pack(run)) as archive:
        assert sorted(archive.namelist()) == ['roads/args.yaml', 'roads/results.csv',
                                              'roads/score_test.json', 'roads/weights/best.pt']
