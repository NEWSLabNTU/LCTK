"""setup/dist/merge-manifest.py: payload entries into the manifest the front end reads."""

from __future__ import annotations

import importlib.util
import sys
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
sys.path.insert(0, str(ROOT / "dist" / "lctk" / "src"))

from lctk import payload

spec = importlib.util.spec_from_file_location(
    "merge_manifest", ROOT / "setup/dist/merge-manifest.py"
)
merge_manifest = importlib.util.module_from_spec(spec)
spec.loader.exec_module(merge_manifest)


def entry(distro, arch, version="1.0", url=None):
    return {
        "version": version,
        "distro": distro,
        "arch": arch,
        "url": url or f"https://example.invalid/lctk-{version}-{distro}-{arch}.tar.xz",
        "size": 10,
        "sha256": "a" * 64,
    }


def test_entries_merge_into_what_the_front_end_reads():
    man = merge_manifest.merge(
        "1.0",
        [
            entry("humble", "x86_64"),
            entry("humble", "aarch64"),
            entry("jazzy", "x86_64"),
        ],
    )
    assert sorted(payload.downloads(man, "x86_64")) == ["humble", "jazzy"]
    assert sorted(payload.downloads(man, "aarch64")) == ["humble"]
    assert payload.downloads(man, "aarch64")["humble"]["size"] == 10


@pytest.mark.parametrize(
    "entries, message",
    [
        ([entry("humble", "x86_64", version="0.9")], "expected 1.0"),
        ([entry("humble", "x86_64", url="lctk.tar.xz")], "https"),
        ([entry("humble", "x86_64"), entry("humble", "x86_64")], "two entries"),
        ([], "no payload"),
    ],
)
def test_bad_entries_are_refused(entries, message):
    with pytest.raises(ValueError, match=message):
        merge_manifest.merge("1.0", entries)
