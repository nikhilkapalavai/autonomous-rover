"""Packs the full training into one notebook for Kaggle, which lends out graphics cards for free.

    python -m roadcheck.kaggle

Writes data/train_on_kaggle.ipynb with this folder's code inside it, so it is the only file to upload.
"""
import base64
import io
import json
import zipfile
from pathlib import Path

from roadcheck.fetch import DATA

INTRO = '''# Train the road-damage detector

1. In the settings on the right, set **Accelerator** to **GPU T4 x2** and turn **Internet** on. Both need
   a phone number confirmed in your Kaggle account. Don't pick the P100, which is too old for this.
2. Press **Save Version**, choose **Save & Run All**, and press **Save**. You can then close the page.
3. When it finishes, open the version's **Output** and download `roads.zip`.

It tries every step on a few photos first, then trains for {hours} hours. Kaggle stops a run at 12 hours.
'''

UNPACK = '''# The project's own code, packed as text so this notebook is the only file to upload.
import base64, io, sys, zipfile
CODE = '{code}'
zipfile.ZipFile(io.BytesIO(base64.b64decode(CODE))).extractall('{folder}')
sys.path.insert(0, '{folder}')
from roadcheck.train import need_graphics_card
need_graphics_card()'''

INSTALL = '%pip install -q "ultralytics>=8.3,<9"'

CHECK = '''# Every step on a few photos. If something is wrong, it shows here and not hours from now.
from roadcheck import full
sys.argv = 'full --trial --photos 64 --epochs 1 --size 160 --workers 4 --name check'.split()
full.main()'''

TRAIN = '''# The real training. The detector is kept even if a later step fails.
import shutil, traceback
from pathlib import Path
sys.argv = 'full --hours {hours} --workers 4'.split()
try:
    full.main()
except Exception:
    traceback.print_exc()
data = Path('{folder}/data')
for path in (data / 'roads.zip', data / 'runs/roads/weights/best.pt'):
    if path.exists():
        print('Saved', shutil.copy(path, '{output}'))'''


def pack_code():
    """The roadcheck folder as a zip, in text form."""
    here, packed = Path(__file__).parent, io.BytesIO()
    with zipfile.ZipFile(packed, 'w', zipfile.ZIP_DEFLATED) as archive:
        for path in sorted(here.iterdir()):
            if path.suffix in ('.py', '.json', '.html'):
                archive.write(path, f'roadcheck/{path.name}')
    return base64.b64encode(packed.getvalue()).decode()


def notebook(hours=9, folder='/tmp/road_damage', output='/kaggle/working'):
    unpack = UNPACK.format(code=pack_code(), folder=folder)
    train = TRAIN.format(hours=hours, folder=folder, output=output)
    cells = [{'cell_type': 'markdown', 'metadata': {}, 'source': INTRO.format(hours=hours)}]
    cells += [{'cell_type': 'code', 'metadata': {}, 'execution_count': None, 'outputs': [], 'source': text}
              for text in (unpack, INSTALL, CHECK, train)]
    return {'nbformat': 4, 'nbformat_minor': 4, 'cells': cells, 'metadata': {
        'kernelspec': {'name': 'python3', 'display_name': 'Python 3', 'language': 'python'},
        'language_info': {'name': 'python'},
        'kaggle': {'accelerator': 'nvidiaTeslaT4', 'isGpuEnabled': True, 'isInternetEnabled': True}}}


if __name__ == '__main__':
    target = DATA / 'train_on_kaggle.ipynb'
    target.write_text(json.dumps(notebook(), indent=1), encoding='utf8')
    print(target)
