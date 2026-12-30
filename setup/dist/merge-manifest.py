#!/usr/bin/env python3
"""Merge payload manifest entries into the manifest.json the wheel ships.

Each `build-payload.sh` run writes one entry, lctk-<version>-<distro>-<arch>.json
(version, distro, arch, url, size, sha256). The front end reads the merged form:

    {"version": "<version>",
     "payloads": {"<distro>": {"<arch>": {"url": ..., "size": ..., "sha256": ...}}}}

Every entry must name the same version, which must be --version, and carry an
absolute URL; a duplicate (distro, arch) is refused.

Usage: merge-manifest.py --version V --out manifest.json ENTRY.json...
"""

from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path


def merge(version: str, entries: list[dict]) -> dict:
    payloads: dict[str, dict[str, dict]] = {}
    for e in entries:
        where = f"{e.get('distro')}-{e.get('arch')}"
        if e.get("version") != version:
            raise ValueError(f"{where}: version {e.get('version')}, expected {version}")
        if not str(e.get("url", "")).startswith("https://"):
            raise ValueError(f"{where}: url {e.get('url')!r} is not an https URL")
        by_arch = payloads.setdefault(e["distro"], {})
        if e["arch"] in by_arch:
            raise ValueError(f"{where}: two entries")
        by_arch[e["arch"]] = {
            "url": e["url"],
            "size": int(e["size"]),
            "sha256": e["sha256"],
        }
    if not payloads:
        raise ValueError("no payload entries")
    return {"version": version, "payloads": payloads}


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__.split("\n\n")[0])
    parser.add_argument("--version", required=True)
    parser.add_argument("--out", required=True, type=Path)
    parser.add_argument("entries", nargs="+", type=Path)
    args = parser.parse_args()
    try:
        manifest = merge(
            args.version, [json.loads(p.read_text()) for p in args.entries]
        )
    except ValueError as e:
        print(f"merge-manifest: {e}", file=sys.stderr)
        return 1
    args.out.write_text(json.dumps(manifest, indent=2, sort_keys=True) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
