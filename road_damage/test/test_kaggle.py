import json
import sys
from pathlib import Path

from roadcheck import kaggle


def test_the_notebook_unpacks_this_code_and_saves_the_detector(tmp_path, monkeypatch, capsys):
    folder, output = tmp_path / 'code', tmp_path / 'out'
    output.mkdir()
    book = json.loads(json.dumps(kaggle.notebook(9, folder.as_posix(), output.as_posix())))
    unpack, install, check, train = [c['source'] for c in book['cells'] if c['cell_type'] == 'code']
    exec(compile(unpack.split('sys.path')[0], 'unpack', 'exec'), {})
    here = Path(kaggle.__file__).parent
    for name in ('full.py', 'train.py', 'split.json', 'map.html'):
        assert (folder / 'roadcheck' / name).read_bytes() == (here / name).read_bytes()
    assert not list(folder.rglob('*.pyc')) and install.startswith('%pip')
    compile(check, 'check', 'exec')

    class Full:                                   # training works, then scoring fails
        @staticmethod
        def main():
            assert sys.argv == ['full', '--hours', '9', '--workers', '4']
            (folder / 'data/runs/roads/weights').mkdir(parents=True)
            (folder / 'data/runs/roads/weights/best.pt').write_text('detector')
            raise ValueError('scoring failed')

    monkeypatch.setattr(sys, 'argv', [])
    exec(compile(train, 'train', 'exec'), {'full': Full, 'sys': sys})
    assert (output / 'best.pt').read_text() == 'detector'
    assert 'scoring failed' in capsys.readouterr().err
