"""Fetch the EuRoC bags MH_01_easy, MH_02_easy and MH_03_medium into a folder (needs requests).

    python3 docker/demo/fetch_euroc.py <data> [sequence ...]

The former ETH server is gone. The dataset is now one 12.7 GB machine_hall.zip in the ETH
Research Collection (DOI 10.3929/ethz-b-000690084); only the wanted bags are read from it, with
HTTP range requests.
"""
import io
import shutil
import sys
import zipfile
from pathlib import Path

import requests

URL = ("https://www.research-collection.ethz.ch/server/api/core/bitstreams/"
       "7b2419c1-62b5-4714-b7f8-485e5fe3e5fe/content")
SEQUENCES = ("MH_01_easy", "MH_02_easy", "MH_03_medium")


class RemoteFile(io.RawIOBase):
    """Read-only, seekable view of a file behind an HTTP server that supports ranges."""

    def __init__(self, url):
        super().__init__()
        self.url, self.position = url, 0
        self.session = requests.Session()
        reply = self.session.get(url, headers={"Range": "bytes=0-0"}, timeout=60)
        reply.raise_for_status()
        self.size = int(reply.headers["Content-Range"].split("/")[1])

    def readable(self):
        return True

    def seekable(self):
        return True

    def tell(self):
        return self.position

    def seek(self, offset, whence=io.SEEK_SET):
        base = {io.SEEK_SET: 0, io.SEEK_CUR: self.position, io.SEEK_END: self.size}[whence]
        self.position = base + offset
        return self.position

    def readinto(self, buffer):
        end = min(self.position + len(buffer), self.size) - 1
        if end < self.position:
            return 0
        reply = self.session.get(
            self.url, headers={"Range": f"bytes={self.position}-{end}"}, timeout=120)
        reply.raise_for_status()
        buffer[:len(reply.content)] = reply.content
        self.position += len(reply.content)
        return len(reply.content)


def main():
    target = Path(sys.argv[1])
    target.mkdir(parents=True, exist_ok=True)
    wanted = sys.argv[2:] or SEQUENCES
    with zipfile.ZipFile(io.BufferedReader(RemoteFile(URL), buffer_size=16 << 20)) as archive:
        for name in wanted:
            bag = target / f"{name}.bag"
            if bag.exists():
                print(f"{bag} is already there")
                continue
            part = bag.with_suffix(".part")
            with archive.open(f"machine_hall/{name}/{name}.bag") as source, part.open("wb") as out:
                shutil.copyfileobj(source, out, 16 << 20)
            part.rename(bag)
            print(f"{bag}: {bag.stat().st_size} bytes")


if __name__ == "__main__":
    main()
