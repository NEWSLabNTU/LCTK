"""Host settings: what differs between machines, kept out of the committed lctk.yaml.

`.lctk/local.yaml` holds them, and environment variables override it. Nothing here
describes the rig; everything here would be wrong on another host.
"""

from __future__ import annotations

import os
from dataclasses import dataclass
from pathlib import Path

import yaml

from .project import STATE_DIR, ProjectError

LOCAL_NAME = "local.yaml"
DATA_SCHEME = "data://"

_KEYS = {"data_root", "review_port", "review_bind_host", "rviz", "ros_domain_id"}


@dataclass(frozen=True)
class LocalSettings:
    data_root: Path | None = None
    review_port: int = 8090
    review_bind_host: str = "127.0.0.1"
    rviz: bool = False
    ros_domain_id: int | None = None


def load_local(project_dir: Path) -> LocalSettings:
    path = project_dir / STATE_DIR / LOCAL_NAME
    raw: dict = {}
    if path.is_file():
        try:
            raw = yaml.safe_load(path.read_text(encoding="utf-8")) or {}
        except yaml.YAMLError as error:
            raise ProjectError(f"{path}: not valid YAML: {error}") from error
        if not isinstance(raw, dict):
            raise ProjectError(f"{path} must be a mapping")
        unknown = sorted(set(raw) - _KEYS)
        if unknown:
            raise ProjectError(
                f"{path}: unknown key(s) {', '.join(unknown)}; "
                f"accepted: {', '.join(sorted(_KEYS))}"
            )
    env = os.environ
    data_root = env.get("LCTK_DATA_ROOT") or raw.get("data_root")
    if data_root is not None:
        data_root = Path(str(data_root)).expanduser()
        if not data_root.is_absolute():
            data_root = (project_dir / data_root).resolve()
    port = env.get("LCTK_REVIEW_PORT") or raw.get("review_port", 8090)
    domain = env.get("ROS_DOMAIN_ID") or raw.get("ros_domain_id")
    return LocalSettings(
        data_root=data_root,
        review_port=int(port),
        review_bind_host=str(
            env.get("LCTK_REVIEW_BIND_HOST") or raw.get("review_bind_host", "127.0.0.1")
        ),
        rviz=bool(raw.get("rviz", False)),
        ros_domain_id=None if domain is None else int(domain),
    )


def resolve_data_path(location: str, project_dir: Path, local: LocalSettings) -> Path:
    """`data://x` against the data root; anything else against the project directory."""
    if location.startswith(DATA_SCHEME):
        if local.data_root is None:
            raise ProjectError(
                f"'{location}' needs a data root: set data_root in "
                f"{STATE_DIR}/{LOCAL_NAME} or LCTK_DATA_ROOT"
            )
        return local.data_root / location[len(DATA_SCHEME) :]
    path = Path(location).expanduser()
    return path if path.is_absolute() else (project_dir / path)
