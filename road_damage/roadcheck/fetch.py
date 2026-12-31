"""Downloads the road photos. Nothing here is saved to git.

    python -m roadcheck.fetch labelled United_States Japan   # training photos with labels
    python -m roadcheck.fetch trips 11617281 10423561        # street photos with GPS

The labelled photos (RDD2022, Arya et al.) are one 13.3 GB archive on Figshare holding a file
per country. Only the requested countries are read from it, and each is checked against the
archive's own checksum.
"""
import json
import struct
import sys
import time
import urllib.request
import zipfile
import zlib
from concurrent.futures import ThreadPoolExecutor
from http.client import HTTPException
from pathlib import Path
from urllib.error import HTTPError

DATA = Path(__file__).resolve().parents[1] / 'data'
RECORD = 'https://api.figshare.com/v2/articles/21431547'
PHOTOS = 'https://api.kartaview.org/2.0/sequence'
CHUNK = 1 << 20


def ask(url, headers=None):
    request = urllib.request.Request(url, headers={'User-Agent': 'python-client/1.0', **(headers or {})})
    return urllib.request.urlopen(request, timeout=60)


def get(url, tries=5, wait=5):
    """A whole small file. A dropped connection is tried again after a longer and longer wait."""
    for attempt in range(1, tries + 1):
        try:
            with ask(url) as reply:
                return reply.read()
        except (OSError, HTTPException) as error:
            refused = isinstance(error, HTTPError) and error.code < 500 and error.code != 429
            if refused or attempt == tries:
                raise
            time.sleep(wait * 2 ** (attempt - 1))


def read_part(url, start, end):
    """Bytes start to end - 1 of a remote file."""
    with ask(url, {'Range': f'bytes={start}-{end - 1}'}) as reply:
        if reply.status != 206:
            raise OSError('The server sent the whole file instead of the part asked for')
        return reply.read()


class RemoteTail:
    """Just enough of a file object for zipfile to read the index at the end of an archive."""

    def __init__(self, url, tail=1 << 16):
        with ask(url, {'Range': 'bytes=0-0'}) as reply:
            self.size = int(reply.headers['Content-Range'].split('/')[1])
        self.start = max(self.size - tail, 0)
        self.bytes = read_part(url, self.start, self.size)
        self.at = 0

    def seekable(self):
        return True

    def tell(self):
        return self.at

    def seek(self, offset, whence=0):
        self.at = offset + {0: 0, 1: self.at, 2: self.size}[whence]
        return self.at

    def read(self, n=-1):
        begin = self.at - self.start
        if begin < 0:
            raise OSError('Tried to read outside the index')
        piece = self.bytes[begin:] if n < 0 else self.bytes[begin:begin + n]
        self.at += len(piece)
        return piece


def labelled(country):
    """Fetch one country's photos and labels, check them and unpack them."""
    folder = DATA / 'labelled' / country
    if folder.exists():
        return folder
    files = json.load(ask(RECORD))['files']
    url = next(f['download_url'] for f in files if f['name'].endswith('.zip'))
    entry = zipfile.ZipFile(RemoteTail(url)).getinfo(f'RDD2022/{country}.zip')
    if entry.compress_type != zipfile.ZIP_STORED:
        raise OSError('The archive has changed: this file is now compressed')
    head = read_part(url, entry.header_offset, entry.header_offset + 30)
    start = entry.header_offset + 30 + sum(struct.unpack('<HH', head[26:30]))
    target = DATA / f'{country}.zip'
    target.parent.mkdir(parents=True, exist_ok=True)
    check = done = 0
    with ask(url, {'Range': f'bytes={start}-{start + entry.file_size - 1}'}) as reply, \
            open(target, 'wb') as out:
        while chunk := reply.read(CHUNK):
            out.write(chunk)
            check = zlib.crc32(chunk, check)
            done += len(chunk)
    if (done, check) != (entry.file_size, entry.CRC):
        target.unlink()
        raise OSError(f'{country} arrived damaged, please run this again')
    unpacking = folder.with_name(country + '.part')
    with zipfile.ZipFile(target) as archive:
        archive.extractall(unpacking)       # zipfile refuses paths outside the folder
    unpacking.rename(folder)
    target.unlink()
    return folder


def trip(number):
    """Fetch the GPS records and photos of one KartaView trip."""
    folder = DATA / 'trips' / str(number)
    folder.mkdir(parents=True, exist_ok=True)
    saved = folder / 'trip.json'
    records, page = json.loads(saved.read_text()) if saved.exists() else [], 1
    while not saved.exists():
        result = json.loads(get(f'{PHOTOS}/{number}/photos?itemsPerPage=100&page={page}'))['result']
        records += result['data'] or []
        page += 1
        if not result['hasMoreData']:
            records.sort(key=lambda r: int(r['sequenceIndex']))
            saved.write_text(json.dumps(records))

    def save(record):
        target = folder / f"{int(record['sequenceIndex']):05d}.jpg"
        if not target.exists():
            target.write_bytes(get(record['imageLthUrl']))

    with ThreadPoolExecutor(2) as pool:      # a few at a time, to be polite to a free service
        list(pool.map(save, records))
    return folder


if __name__ == '__main__':
    what, *names = sys.argv[1:]
    for item in names:
        print({'labelled': labelled, 'trips': trip}[what](item))
