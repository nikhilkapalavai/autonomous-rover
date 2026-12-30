import zipfile

import pytest

from roadcheck import fetch


@pytest.fixture
def server(tmp_path, monkeypatch):
    """A small stand-in for the archive on Figshare."""
    inner = tmp_path / 'inner.zip'
    with zipfile.ZipFile(inner, 'w') as z:
        z.writestr('United_States/train/images/United_States_000001.jpg', b'photo' * 5000)
    outer = tmp_path / 'outer.zip'
    with zipfile.ZipFile(outer, 'w', zipfile.ZIP_STORED) as z:
        z.writestr('RDD2022/Norway.zip', bytes(300_000))
        z.write(inner, 'RDD2022/United_States.zip')
        z.writestr('RDD2022/Japan.zip', bytes(300_000))
    content = bytearray(outer.read_bytes())
    asked = []

    class Reply:
        def __init__(self, data, headers=None):
            self.data, self.headers, self.status, self.at = data, headers or {}, 206, 0

        def __enter__(self):
            return self

        def __exit__(self, *_):
            return False

        def read(self, n=-1):
            piece = self.data[self.at:] if n < 0 else self.data[self.at:self.at + n]
            self.at += len(piece)
            return bytes(piece)

    def ask(url, headers=None):
        if url == fetch.RECORD:
            return Reply(b'{"files": [{"name": "all.zip", "download_url": "archive"}]}')
        first, last = map(int, headers['Range'][6:].split('-'))
        asked.append(last - first + 1)
        return Reply(content[first:last + 1], {'Content-Range': f'bytes {first}-{last}/{len(content)}'})

    monkeypatch.setattr(fetch, 'ask', ask)
    monkeypatch.setattr(fetch, 'DATA', tmp_path / 'data')
    return content, asked


def test_only_the_wanted_country_is_downloaded(server):
    content, asked = server
    folder = fetch.labelled('United_States')
    assert len(list(folder.rglob('*.jpg'))) == 1
    assert sum(asked) < len(content) / 3
    assert not list(fetch.DATA.glob('*.zip'))


def test_a_damaged_download_is_thrown_away(server):
    content, _ = server
    content[content.index(b'photophoto') + 20] ^= 1
    with pytest.raises(OSError, match='damaged'):
        fetch.labelled('United_States')
    assert not list(fetch.DATA.iterdir())
