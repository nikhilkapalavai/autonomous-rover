import json

from roadcheck import train
from roadcheck.labels import number

LABEL = '''<annotation><size><width>640</width><height>640</height></size>
<object><name>D40</name><bndbox><xmin>100</xmin><ymin>300</ymin><xmax>200</xmax><ymax>350</ymax></bndbox></object>
</annotation>'''


def test_held_out_and_dropped_photos_are_never_trained_on(tmp_path, monkeypatch):
    for country in ('United_States', 'Japan'):
        images = tmp_path / country / 'train' / 'images'
        labels = tmp_path / country / 'train' / 'annotations' / 'xmls'
        images.mkdir(parents=True)
        labels.mkdir(parents=True)
        for i in range(10):
            (images / f'{country}_{i:06d}.jpg').touch()
            (labels / f'{country}_{i:06d}.xml').write_text(LABEL)
    split = tmp_path / 'split.json'
    split.write_text(json.dumps({'test': [[1, 7], [3]], 'choose': [[2]], 'dropped': [5]}))
    monkeypatch.setattr(train, 'DATA', tmp_path)
    monkeypatch.setattr(train, 'SPLIT', split)
    monkeypatch.setattr(train, 'labelled', lambda country: tmp_path / country)

    def listed(part):
        names = [line.rsplit('/', 1)[1] for line in (tmp_path / f'{part}.txt').read_text().splitlines()]
        return {c: sorted(number(n) for n in names if n.startswith(c)) for c in ('United_States', 'Japan')}

    train.prepare(['United_States', 'Japan'])
    assert listed('train') == {'United_States': [0, 4, 6, 8, 9], 'Japan': list(range(10))}
    assert listed('test') == {'United_States': [1, 3, 7], 'Japan': []}
    assert listed('choose') == {'United_States': [2], 'Japan': []}
    label = tmp_path / 'Japan' / 'train' / 'labels' / 'Japan_000000.txt'
    assert label.read_text() == '3 0.234375 0.507812 0.156250 0.078125'
    train.prepare(['United_States', 'Japan'], most=4)
    assert sum(map(len, listed('train').values())) == 4 and listed('test')['United_States'] == [1, 3, 7]
