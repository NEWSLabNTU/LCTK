# Installing with pip

`pip install lctk` installs LCTK on a host that already has ROS 2, without the source
tree. It is the way to *use* LCTK; build from source ([Installation](./installation.md))
to work on it.

> **Status:** the release workflow that publishes `lctk` to PyPI has not run yet. Until
> it does, build a payload yourself (see [Building a payload](#building-a-payload)) and
> install it with `lctk install --from`.

## What gets installed

The `lctk` package from pip is a small pure-Python **front end**. It carries no ROS
code. The calibration nodes, interfaces and launch files live in a **payload**: a
relocatable `colcon build --merge-install` of LCTK, built once per ROS distro and CPU
and attached to each GitHub release.

On first use the front end downloads the payload for this host, checks its size and
sha256 against the manifest shipped inside the wheel, unpacks it into a scratch
directory, checks the payload's own `payload.json` (version, distro, CPU), and only then
renames it into

```
$LCTK_HOME/<version>/<distro>-<arch>/      # default ~/.local/share/lctk
```

so a payload is either complete or absent. Several versions can sit side by side; a
front end only ever runs its own version's payload.

## Install

```bash
source /opt/ros/humble/setup.bash
pip install lctk
lctk install            # optional: the first command downloads it anyway
lctk version
```

The payload links against ROS and a few system libraries (OpenCV, among others) that it
does not carry. Its `package.xml` files are installed with it, so rosdep can install
what it needs:

```bash
rosdep install --from-paths "$(lctk exec sh -c 'echo $LCTK_PAYLOAD')/share" \
    --ignore-src -y --skip-keys "rclrs ament_cargo ament_python"
```

## Using it

Every command other than the three below is the payload's own `lctk`, run with its
arguments unchanged:

| Command | Answered by |
|---|---|
| `lctk install [--from ARCHIVE] [--force]` | the front end: installs the payload |
| `lctk version` | the front end: front-end version, payload version and path, ROS distro |
| `lctk exec CMD [ARG...]` | the front end: runs any command in the payload's environment, e.g. `lctk exec ros2 launch lctk_launch calibrate.launch.py ...` |
| anything else (`lctk run`, `lctk plan`, ...) | the payload |

Payload processes run with the payload prefix on `AMENT_PREFIX_PATH`, its `lib/` on
`LD_LIBRARY_PATH`, its Python packages on `PYTHONPATH` and its `bin/` on `PATH`. The
ament index is how nodes find interfaces and launch files, so an RPATH alone would not
be enough. If no ROS is sourced in the shell, the front end sources
`/opt/ros/<distro>/setup.bash` for the child process.

## Which ROS distro

The front end picks the distro in this order:

1. `LCTK_ROS_DISTRO`
2. `ROS_DISTRO` (set by sourcing ROS)
3. the only distro under `/opt/ros`

A distro the release has no payload for is refused, naming the distros it does serve and
the `source` command that fixes it. `LCTK_ROS_DISTRO` contradicting a sourced
`ROS_DISTRO` is refused too: a process cannot load two distros' libraries.

## Offline hosts

Download `lctk-<version>-<distro>-<arch>.tar.xz` from the GitHub release on another
machine, copy it over, then:

```bash
pip install lctk-<version>-py3-none-any.whl     # also from the release
lctk install --from lctk-<version>-<distro>-<arch>.tar.xz
```

An archive the release names is held to the same size and sha256 check as a download.
With `LCTK_NO_DOWNLOAD=1` the front end never downloads; a missing payload is an error
naming `lctk install --from`.

## Environment variables

| Variable | Effect |
|---|---|
| `LCTK_HOME` | where payloads are installed (default `~/.local/share/lctk`) |
| `LCTK_ROS_DISTRO` | the ROS distro to use, over `ROS_DISTRO` |
| `LCTK_NO_DOWNLOAD` | never download |
| `LCTK_PREFIX` | run this LCTK install space instead of a payload, e.g. a source build's `install/` (no download, no version check) |

## Building a payload

From a source checkout with a working `just build`:

```bash
just payload            # tmp/dist/out/lctk-<version>-<distro>-<arch>.tar.xz + .json
just check-payload      # unpack it elsewhere and run nodes, interfaces, launch files
just wheel              # tmp/dist/wheel/lctk-<version>-py3-none-any.whl
```

`just payload` builds into its own `tmp/dist/build` and `tmp/dist/install`, never the
development `build/` and `install/`. The version is the front end's `__version__` in
`dist/lctk/src/lctk/__init__.py`; payload and front end always share it.
