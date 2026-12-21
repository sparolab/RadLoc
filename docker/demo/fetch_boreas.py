"""Download the radar scans and radar poses of one Boreas sequence.

    python3 fetch_boreas.py <data_dir> [sequence] [--workers 16]

Boreas (https://www.boreas.utias.utoronto.ca) is served from a public S3 bucket
without a login. Only ``radar/*.png`` and ``applanix/radar_poses.csv`` are
fetched (about 1.3 GB for boreas-2021-01-19-15-08: 3,780 scans). Files already
present with the listed size are skipped, so an interrupted run resumes.
"""

from __future__ import annotations

import argparse
import re
import shutil
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

BUCKET = "https://boreas.s3.amazonaws.com/"


def list_keys(prefix: str) -> list[tuple[str, int]]:
    keys, token = [], None
    while True:
        query = {"list-type": "2", "prefix": prefix}
        if token:
            query["continuation-token"] = token
        with urllib.request.urlopen(BUCKET + "?" + urllib.parse.urlencode(query), timeout=60) as r:
            xml = r.read().decode()
        keys += [(k, int(s)) for k, s in re.findall(r"<Key>([^<]*)</Key>.*?<Size>(\d+)</Size>", xml)]
        match = re.search(r"<NextContinuationToken>([^<]*)</NextContinuationToken>", xml)
        if not match:
            return keys
        token = match.group(1)


def fetch(key: str, size: int, root: Path) -> bool:
    dest = root / key
    if dest.is_file() and dest.stat().st_size == size:
        return False
    dest.parent.mkdir(parents=True, exist_ok=True)
    part = dest.with_name(dest.name + ".part")
    for attempt in range(5):
        try:
            with urllib.request.urlopen(BUCKET + urllib.parse.quote(key), timeout=120) as r, open(part, "wb") as f:
                shutil.copyfileobj(r, f)
            if part.stat().st_size == size:
                part.replace(dest)
                return True
        except OSError:
            if attempt == 4:
                raise
    raise OSError(f"{key}: size mismatch after retries")


def main() -> None:
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument("data_dir")
    p.add_argument("sequence", nargs="?", default="boreas-2021-01-19-15-08")
    p.add_argument("--workers", type=int, default=16)
    a = p.parse_args()
    root = Path(a.data_dir)
    # Polar scans only: radar/cart/ and radar/mask/ (Cartesian renderings) are skipped.
    radar = a.sequence + "/radar/"
    keys = [(k, s) for k, s in list_keys(radar) if k.endswith(".png") and "/" not in k[len(radar):]]
    keys += [(k, s) for k, s in list_keys(a.sequence + "/applanix/radar_poses.csv")]
    total = sum(s for _, s in keys)
    print(f"{a.sequence}: {len(keys)} files, {total / 1e9:.2f} GB", flush=True)
    with ThreadPoolExecutor(a.workers) as pool:
        fetched = sum(pool.map(lambda ks: fetch(ks[0], ks[1], root), keys))
    print(f"fetched {fetched}, already present {len(keys) - fetched}; data in {root / a.sequence}")


if __name__ == "__main__":
    main()
