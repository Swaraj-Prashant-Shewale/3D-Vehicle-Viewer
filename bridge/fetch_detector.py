#!/usr/bin/env python3
"""Download a YOLOX ONNX model for the camera labels, and check it against a pinned SHA-256.

    python3 bridge/fetch_detector.py              # yolox_tiny (416 px, 20 MB): the default for labels.model
    python3 bridge/fetch_detector.py --model s    # yolox_s (640 px, 36 MB): better at range, needs the GPU on a Jetson
    python3 bridge/fetch_detector.py --model nano # yolox_nano (416 px, 3.7 MB): lightest, least accurate

Files come from the YOLOX project's GitHub release 0.1.1rc0 (Megvii, Apache-2.0) and go to bridge/detector_models/.
The hashes below are of the files as published on 2026-12-16; a file that does not match is deleted, not used.
"""
import argparse
import hashlib
import os
import sys
import tempfile
import urllib.request

BASE = "https://github.com/Megvii-BaseDetection/YOLOX/releases/download/0.1.1rc0/"
MODELS = {  # name -> (size in bytes, sha256)
    "nano": (3_659_407, "c789161ed43c8269fcd4e67c67eeeb4e80c622da2eb296a20bc6007bd18a0b7d"),
    "tiny": (20_219_662, "427cc366d34e27ff7a03e2899b5e3671425c262ea2291f88bb942bc1cc70b0f7"),
    "s": (35_858_002, "c5c2d13e59ae883e6af3b45daea64af4833a4951c92d116ec270d9ddbe998063"),
}


def sha256(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(1 << 20), b""):
            h.update(chunk)
    return h.hexdigest()


def fetch(name: str, dest_dir: str, url_base: str = BASE) -> str:
    size, digest = MODELS[name]
    os.makedirs(dest_dir, exist_ok=True)
    dest = os.path.join(dest_dir, f"yolox_{name}.onnx")
    if os.path.isfile(dest) and sha256(dest) == digest:
        print(f"{dest} is already here and matches the pinned hash")
        return dest
    url = f"{url_base}yolox_{name}.onnx"
    print(f"downloading {url} ({size / 1e6:.1f} MB) ...")
    fd, tmp = tempfile.mkstemp(dir=dest_dir, suffix=".part")
    try:
        with os.fdopen(fd, "wb") as out, urllib.request.urlopen(url, timeout=60) as resp:
            while True:
                chunk = resp.read(1 << 20)
                if not chunk:
                    break
                out.write(chunk)
                if out.tell() > size * 1.01:
                    raise RuntimeError("file is larger than expected")
        got = sha256(tmp)
        if got != digest:
            raise RuntimeError(f"SHA-256 mismatch: expected {digest}, got {got}")
        os.chmod(tmp, 0o644)  # mkstemp makes it private to this user; the bridge may run as another
        os.replace(tmp, dest)
    finally:
        if os.path.exists(tmp):
            os.remove(tmp)
    print(f"saved {dest} (SHA-256 verified)")
    return dest


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--model", choices=sorted(MODELS), default="tiny")
    ap.add_argument("--dest", default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "detector_models"))
    a = ap.parse_args()
    try:
        fetch(a.model, a.dest)
    except Exception as e:
        print(f"failed: {e}", file=sys.stderr)
        sys.exit(1)


if __name__ == "__main__":
    main()
