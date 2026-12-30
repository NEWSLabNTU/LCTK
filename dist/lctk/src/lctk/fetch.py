"""Download a payload archive, check it, and install it.

An archive is a ``.tar.xz`` of one payload prefix with its ``payload.json`` at
the top (``setup/dist/build-payload.sh``). A download is checked against the
manifest's size and sha256 before anything is unpacked; the archive is then
unpacked into a scratch directory beside its destination, its payload.json is
checked against this front end's version, distro and CPU, and only then is it
renamed into place. A payload directory is therefore complete or absent: an
interrupted download leaves a ``.part`` file, never half a payload.
"""

from __future__ import annotations

import hashlib
import os
import shutil
import sys
import tarfile
import tempfile
import urllib.error
import urllib.request
from collections.abc import Iterator, Mapping
from pathlib import Path

from lctk import __version__
from lctk.payload import Payload, PayloadError, check_meta, read_meta, unavailable

CHUNK = 1 << 20
NO_DOWNLOAD_VAR = "LCTK_NO_DOWNLOAD"
RETRIES = 3


class FetchError(RuntimeError):
    """A download, check or unpack that failed."""


def _mb(n: int) -> str:
    return f"{n / 1e6:.1f} MB"


def sha256(path: Path) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(CHUNK), b""):
            h.update(chunk)
    return h.hexdigest()


def verify(path: Path, entry: dict) -> None:
    """Refuse a file whose size or sha256 differs from its manifest entry."""
    size = path.stat().st_size
    if size != int(entry["size"]):
        raise FetchError(f"{path.name}: {size} bytes, the release says {entry['size']}")
    have = sha256(path)
    if have != entry["sha256"]:
        raise FetchError(
            f"{path.name}: sha256 {have}, the release says {entry['sha256']}"
        )


def download(entry: dict, dest_dir: Path, quiet: bool = False) -> Path:
    """Download ``entry`` (url, size, sha256) into ``dest_dir`` and verify it.

    A cut connection resumes where it stopped (an HTTP Range request), at most
    RETRIES times. A file of the wrong size or hash is removed.
    """
    url, size = entry["url"], int(entry["size"])
    dest_dir.mkdir(parents=True, exist_ok=True)
    final = dest_dir / url.rsplit("/", 1)[-1]
    part = final.with_name(final.name + ".part")
    got = 0
    tries = 0
    if not quiet:
        print(f"lctk: downloading {url} ({_mb(size)})", file=sys.stderr)
    with open(part, "wb") as out:
        while True:
            req = urllib.request.Request(
                url, headers={"User-Agent": f"lctk/{__version__}"}
            )
            if got:
                req.add_header("Range", f"bytes={got}-")
            try:
                with urllib.request.urlopen(req, timeout=60) as resp:
                    if got and resp.status != 206:
                        raise FetchError(f"{url} does not resume (HTTP {resp.status})")
                    while True:
                        chunk = resp.read(CHUNK)
                        if not chunk:
                            break
                        out.write(chunk)
                        got += len(chunk)
            except urllib.error.HTTPError as e:
                out.close()
                part.unlink()
                raise FetchError(f"cannot download {url}: {e}") from e
            except (urllib.error.URLError, TimeoutError, ConnectionError) as e:
                if tries >= RETRIES:
                    out.close()
                    part.unlink()
                    raise FetchError(f"cannot download {url}: {e}") from e
            if got >= size or tries >= RETRIES:
                break
            tries += 1
    try:
        verify(part, entry)
    except FetchError:
        part.unlink()
        raise
    part.replace(final)
    return final


def _safe_members(tar: tarfile.TarFile, root: Path) -> Iterator[tarfile.TarInfo]:
    """Refuse a member that would land outside ``root``, or a device node."""
    for m in tar.getmembers():
        target = (root / m.name).resolve()
        if target != root and root not in target.parents:
            raise FetchError(f"archive member escapes the payload: {m.name}")
        if m.isdev():
            raise FetchError(f"archive member is a device: {m.name}")
        if m.issym():
            link = (target.parent / m.linkname).resolve()
            if link != root and root not in link.parents:
                raise FetchError(
                    f"archive link escapes the payload: {m.name} -> {m.linkname}"
                )
        if m.islnk():
            link = (root / m.linkname).resolve()
            if root not in link.parents:
                raise FetchError(
                    f"archive link escapes the payload: {m.name} -> {m.linkname}"
                )
        yield m


def unpack(archive: Path, payload: Payload) -> None:
    """Unpack ``archive`` into ``payload.prefix``, replacing what is there.

    The archive's payload.json must name this front end's version and the
    payload's distro and CPU. Nothing is moved into place until it does.
    """
    dest = payload.prefix
    dest.parent.mkdir(parents=True, exist_ok=True)
    scratch = Path(tempfile.mkdtemp(prefix=".unpack-", dir=dest.parent))
    old: Path | None = None
    try:
        root = scratch.resolve()
        try:
            with tarfile.open(archive, "r:*") as tar:
                members = list(_safe_members(tar, root))
                tar.extractall(root, members=members)
        except tarfile.TarError as e:
            raise FetchError(
                f"{archive.name} is not a readable payload archive: {e}"
            ) from e
        check_meta(read_meta(root), payload.distro, payload.arch, archive.name)
        if dest.exists():
            old = Path(tempfile.mkdtemp(prefix=".old-", dir=dest.parent))
            dest.rename(old / dest.name)
        try:
            root.rename(dest)
        except OSError:
            if old is not None:
                (old / dest.name).rename(dest)
                old = None
            raise
    finally:
        shutil.rmtree(scratch, ignore_errors=True)
        if old is not None:
            shutil.rmtree(old, ignore_errors=True)


def install(
    payload: Payload,
    from_file: Path | None = None,
    manifest_entry: dict | None = None,
    quiet: bool = False,
) -> None:
    """Install ``payload`` from the release, or from an archive on disk.

    An archive on disk is verified against ``manifest_entry`` when the release
    names the same file, so an offline copy is held to the same check as a
    download; payload.json is checked either way.
    """
    if payload.external:
        raise FetchError(
            f"{payload.prefix} is not managed by lctk (LCTK_PREFIX is set)"
        )
    if from_file is not None:
        from_file = from_file.expanduser().resolve()
        if not from_file.is_file():
            raise FetchError(f"no such archive: {from_file}")
        entry = manifest_entry or payload.download
        if entry and entry["url"].rsplit("/", 1)[-1] == from_file.name:
            verify(from_file, entry)
        unpack(from_file, payload)
    else:
        if not payload.download:
            raise unavailable(payload)
        cache = payload.prefix.parent / ".downloads"
        archive = download(payload.download, cache, quiet)
        try:
            unpack(archive, payload)
        finally:
            archive.unlink()
    if not quiet:
        print(
            f"lctk: installed the {payload.distro} payload in {payload.prefix}",
            file=sys.stderr,
        )


def ensure(payload: Payload, env: Mapping[str, str] | None = None) -> None:
    """Install ``payload`` if it is missing, unless downloads are turned off."""
    env = os.environ if env is None else env
    if payload.present:
        if not payload.external:
            check_meta(payload.meta, payload.distro, payload.arch, str(payload.prefix))
        return
    if payload.external:
        raise PayloadError(f"LCTK_PREFIX names {payload.prefix}, which does not exist")
    if not payload.download:
        raise unavailable(payload)
    if env.get(NO_DOWNLOAD_VAR):
        raise FetchError(
            f"the {payload.distro} payload is not installed in {payload.prefix}, and"
            f" {NO_DOWNLOAD_VAR} is set.\n"
            "  Fix: `lctk install`, or on a host with no network"
            " `lctk install --from <archive>` with the archive from the GitHub release."
        )
    install(payload)
