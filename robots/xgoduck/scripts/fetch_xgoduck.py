#!/usr/bin/env python3
"""Fetch only the pinned XGO model, walking policy and BAM sources (about 5 MiB)."""
from __future__ import annotations

import argparse
from concurrent.futures import ThreadPoolExecutor
import hashlib
import json
from pathlib import Path, PurePosixPath
import re
import tempfile
from urllib.request import Request, urlopen

ROOT = Path(__file__).resolve().parents[3]


def blob_hash(content):
    header = f"blob {len(content)}\0".encode()
    return hashlib.sha1(header + content, usedforsecurity=False).hexdigest()


def checked_path(value):
    path = PurePosixPath(value)
    if (not value or path.is_absolute() or ".." in path.parts or "\\" in value
            or path.as_posix() != value or value == "."):
        raise ValueError(f"Unsafe source path: {value!r}")
    return path


def fetch_one(url, destination, expected, offline=False):
    if not re.fullmatch(r"[0-9a-f]{40}", expected):
        raise ValueError("Expected an immutable Git blob hash")
    if destination.is_symlink() or any(p.is_symlink() for p in destination.parents):
        raise ValueError(f"Refusing symlink destination: {destination}")
    if destination.exists():
        if blob_hash(destination.read_bytes()) != expected:
            raise ValueError(f"Existing file differs from lock; preserve it first: {destination}")
        return False
    if offline:
        raise FileNotFoundError(f"Pinned source is missing: {destination}")
    destination.parent.mkdir(parents=True, exist_ok=True)
    with urlopen(Request(url, headers={"User-Agent": "microduck-ros2-isaac"}), timeout=30) as response:
        content = response.read(16 * 1024 * 1024 + 1)
    if len(content) > 16 * 1024 * 1024 or blob_hash(content) != expected:
        raise ValueError(f"Downloaded file differs from lock: {destination}")
    temporary = None
    try:
        with tempfile.NamedTemporaryFile(dir=destination.parent, prefix=".download-", delete=False) as stream:
            temporary = Path(stream.name)
            stream.write(content)
        temporary.chmod(0o644)
        destination.hardlink_to(temporary)
    finally:
        if temporary is not None:
            temporary.unlink(missing_ok=True)
    return True


def fetch_sources(lock_path=ROOT / "robots/xgoduck/sources.lock.json", destination=ROOT / "reference", offline=False):
    lock = json.loads(lock_path.read_text())
    if lock.get("format") != 1 or lock.get("integrity") != "git-blob-sha1":
        raise ValueError("Unsupported XGO source lock")
    jobs = []
    for source in lock["sources"]:
        if not re.fullmatch(r"[A-Za-z0-9_.-]+/[A-Za-z0-9_.-]+", source["repo"]):
            raise ValueError("Invalid source repository")
        if not re.fullmatch(r"[0-9a-f]{40}", source["commit"]):
            raise ValueError("Source revision must be a full immutable commit")
        folder = checked_path(source["directory"])
        for name, expected in source["files"].items():
            path = checked_path(name)
            url = f"https://raw.githubusercontent.com/{source['repo']}/{source['commit']}/{path}"
            jobs.append((url, destination / folder / path, expected, offline))
    with ThreadPoolExecutor(max_workers=4) as executor:
        changed = list(executor.map(lambda args: fetch_one(*args), jobs))
    return {"files": len(jobs), "downloaded": sum(changed), "verified": len(jobs) - sum(changed)}


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--check", action="store_true", help="Verify local files without network access")
    parser.add_argument("--behaviors", action="store_true", help="Also fetch the seven additional behavior policies and models")
    args = parser.parse_args()
    print(json.dumps(fetch_sources(offline=args.check), indent=2))
    if args.behaviors:
        print(json.dumps(fetch_sources(ROOT / "robots/xgoduck/behaviors.lock.json", offline=args.check), indent=2))


if __name__ == "__main__":
    main()
