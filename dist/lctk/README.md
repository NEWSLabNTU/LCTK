# lctk

The pip front end of [LCTK](https://github.com/NEWSLabNTU/LCTK), the LiDAR and Camera
Toolkit for ROS 2.

```bash
source /opt/ros/humble/setup.bash
pip install lctk
lctk install        # optional: the first command fetches the payload anyway
lctk version
```

This package is pure Python and carries no ROS code. On first use it downloads the
LCTK payload built for this host's ROS distro and CPU from the GitHub release,
checks its size, sha256 and its own `payload.json`, and unpacks it into
`$LCTK_HOME/<version>/<distro>-<arch>` (default `~/.local/share/lctk`). Every
command other than `install`, `version` and `exec` is the payload's own `lctk`.

| Variable | Effect |
|---|---|
| `LCTK_HOME` | where payloads are installed |
| `LCTK_ROS_DISTRO` | the ROS distro to use, over `ROS_DISTRO` |
| `LCTK_NO_DOWNLOAD` | never download; fail naming `lctk install --from` |
| `LCTK_PREFIX` | use this LCTK install space (a source build) instead of a payload |

Offline: download `lctk-<version>-<distro>-<arch>.tar.xz` from the release and run
`lctk install --from <archive>`.

Guide: https://github.com/NEWSLabNTU/LCTK/blob/main/book/src/user-guide/install-pip.md
