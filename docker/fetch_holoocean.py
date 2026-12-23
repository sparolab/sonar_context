"""Download the authors' HoloOcean sample (image, SC, PK, pose) from their public Google Drive folder.

    python3 docker/fetch_holoocean.py <data>

The folder is the one linked from the README. Files that already exist are kept, so the script can be rerun.
"""
import re
import sys
import time
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import requests

ROOT = "1tPEZzdvOCRTILfkeq2X0KLuOM3v53kQL"
LIST_URL = "https://drive.google.com/embeddedfolderview"
FILE_URL = "https://drive.usercontent.google.com/download"
ENTRY = re.compile(r'id="entry-([\w-]+)".*?flip-entry-title">([^<]+)<', re.S)


def listing(folder):
    r = requests.get(LIST_URL, params={"id": folder}, timeout=60)
    r.raise_for_status()
    return [(name, fid) for fid, name in ENTRY.findall(r.text)]


def fetch(job):
    path, fid = job
    if path.exists() and path.stat().st_size:
        return
    for attempt in range(5):
        r = requests.get(FILE_URL, params={"id": fid, "export": "download", "confirm": "t"}, timeout=120)
        if r.ok and "text/html" not in r.headers.get("content-type", ""):
            path.write_bytes(r.content)
            return
        time.sleep(2 ** attempt)
    raise RuntimeError(f"could not download {path.name}")


def main():
    out = Path(sys.argv[1])
    for sub, fid in listing(ROOT):
        (out / sub).mkdir(parents=True, exist_ok=True)
        jobs = [(out / sub / Path(name).name, f) for name, f in listing(fid)]
        with ThreadPoolExecutor(4) as pool:
            list(pool.map(fetch, jobs))
        print(f"{sub}: {len(jobs)} files", flush=True)


if __name__ == "__main__":
    main()
