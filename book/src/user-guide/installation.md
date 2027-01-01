# Installation

Choose the source setup to develop LCTK or run the bundled demo. The wheel option runs without a checkout when a matching release payload is available.

Use Ubuntu 22.04 LTS with ROS 2 Humble for the supported source setup.

- [Build from source](#build-from-source) to develop LCTK or follow workflows that use the repository's `just` recipes, including the sample demo.
- [Install with pip](#install-with-pip) if you already have ROS 2 and have a matching LCTK wheel and payload.

## Build from source

### 1. Clone the repository

```bash
mkdir -p ~/repos
cd ~/repos
git clone --recurse-submodules https://github.com/NEWSLabNTU/LCTK.git
cd LCTK
```

If you already cloned without `--recurse-submodules`, initialize the required submodules from the repository root.

```bash
git submodule update --init --recursive
```

### 2. Install dependencies and build

```bash
./setup.sh
```

Review the installation plan before proceeding. Setup installs system packages and development tools and may ask for your password through `sudo`. When setup finishes, open a new login shell if `just` or `cargo` is missing. Then build and source the workspace.

```bash
just build
source install/setup.bash
```

`just build` builds the ROS 2 workspace with the repository's required settings.

To preview the setup plan, use `./setup.sh --dry-run`. To inspect or verify installed dependencies later, use `./setup.sh --status` or `./setup.sh --verify`.

The default plan installs ROS 2 and its workspace dependencies, Rust and colcon tooling, the system Python stack, and the OpenCV, SFCGAL, packet-capture, and GStreamer dependencies. Use `./setup.sh --list` to see the available step IDs. The table points to focused recovery commands for the source setup.

| If you see | Check or rerun |
|---|---|
| Missing C/C++ compiler or Clang headers | `./setup.sh --only build-tools` |
| Missing `SFCGAL/capi/sfcgal_c.h` | `./setup.sh --only geometric-libs` |
| OpenCV package or headers unresolved | `./setup.sh --only opencv` and reopen the shell to pick up the OpenCV environment. |
| Demo video fails to decode | Run `gst-inspect-1.0 avdec_mpeg4`. If the decoder is missing, rerun `./setup.sh --only gstreamer`, which installs `gstreamer1.0-libav`. |
| NumPy or OpenCV import errors, or setuptools editable-install errors | Inspect which Python installation is being imported. Keep the system packages used by ROS 2 Humble and see [build environment recovery](../developer-guide/build-system.md#recover-by-symptom). |

The [setup steps](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/setup/steps.py) define their dependency order and verification commands.

### 3. Try the sample session

```bash
just check sample3-hollow-velodyne
just demo
```

The demo plays the included LiDAR and camera recording and starts the calibration graph. Its launch status page is at <http://localhost:8000> and assisted capture review is at <http://localhost:8080>. The single board placement in the recording is enough to confirm the pipeline runs. Continue with [Quick Start](./quickstart.md) to inspect the detection streams.

### Optional CUDA toolkit

To install the optional CUDA toolkit on Ubuntu 22.04 x86_64, run the CUDA setup step. For other architectures, including Jetson, use the platform's CUDA installation procedure.

```bash
./setup.sh --only cuda
```

For source setup problems, see [Troubleshooting](./troubleshooting.md).

## Install with pip

The pip front end can run LCTK without a source checkout when a payload is available for your ROS 2 distribution and CPU.

> **Availability.** The `lctk` name on [PyPI](https://pypi.org/project/lctk/) belongs to an unrelated package. Use an official wheel from [LCTK releases](https://github.com/NEWSLabNTU/LCTK/releases) when available, or [build a wheel and payload from source](#building-a-payload).

### Install from a release

Download the wheel from the LCTK release for the version you want to use. The commands below assume ROS 2 Humble. Substitute the actual version for `<version>` in the wheel filename before running them.

```bash
source /opt/ros/humble/setup.bash
pip install ./lctk-<version>-py3-none-any.whl
lctk install
lctk version
```

`lctk install` fetches the payload explicitly. Commands that need the payload, such as `lctk run` or `lctk exec`, also fetch it on first use.

The payload uses system libraries, including ROS and OpenCV. Its installed `package.xml` files let rosdep install the dependencies.

```bash
rosdep install --from-paths "$(lctk exec sh -c 'echo $LCTK_PAYLOAD')/share" \
    --ignore-src -y --skip-keys "rclrs ament_cargo ament_python"
```

### Offline installation

Copy the wheel and the matching `lctk-<version>-<distro>-<arch>.tar.xz` payload from the LCTK release to the offline host. Source the host's ROS 2 environment and substitute the actual filenames.

```bash
pip install ./lctk-<version>-py3-none-any.whl
lctk install --from ./lctk-<version>-<distro>-<arch>.tar.xz
lctk version
```

An archive identified by the release manifest goes through the same size and SHA-256 checks as a download. With `LCTK_NO_DOWNLOAD=1`, commands that need a missing payload report how to install it with `lctk install --from`.

### Building a payload

From a source checkout with a working `just build`, build the matching wheel and payload.

```bash
just payload            # tmp/dist/out/lctk-<version>-<distro>-<arch>.tar.xz and metadata
just check-payload      # unpack it elsewhere and run nodes, interfaces, and launch files
just wheel              # tmp/dist/wheel/lctk-<version>-py3-none-any.whl
```

Use these artifacts with the [offline installation commands](#offline-installation). `just payload` uses its own build and install directories under `tmp/dist/`. The wheel and the payload share the version from `dist/lctk/src/lctk/__init__.py`.

### What gets installed

The wheel contains a pure-Python front end. The ROS 2 nodes, interfaces, and launch files live in the payload, a relocatable merged ROS workspace built for one ROS distribution and CPU.

The front end checks a release download's size and SHA-256 against the wheel's manifest. It extracts the archive to a temporary directory, checks its `payload.json` for the expected version, distribution, and CPU, then renames the directory into place. Multiple versions can coexist under `$LCTK_HOME/<version>/<distro>-<arch>/`. By default, `LCTK_HOME` is `~/.local/share/lctk`.

The front end handles three commands directly. It passes other commands, including `lctk run` and `lctk plan`, to the payload with their arguments unchanged.

| Command | What it does |
|---|---|
| `lctk install [--from ARCHIVE] [--force]` | Installs the payload. |
| `lctk version` | Reports the front-end version, ROS distribution, and payload version and path. |
| `lctk exec CMD [ARG...]` | Runs a command in the payload environment, such as `lctk exec ros2 pkg list`. |

Payload processes see the installed interfaces and launch files through `AMENT_PREFIX_PATH`. The front end also sets `LD_LIBRARY_PATH`, `PYTHONPATH`, and `PATH` for the payload. If ROS is absent from the current shell environment, it sources `/opt/ros/<distro>/setup.bash` for the child process.

### ROS distribution and environment variables

The front end selects the distribution from `LCTK_ROS_DISTRO`, then `ROS_DISTRO`, then the sole distribution under `/opt/ros`. If a release has no compatible payload, the error lists the supported distributions. If the first two variables conflict, start a fresh terminal and source the intended distribution.

| Variable | Effect |
|---|---|
| `LCTK_HOME` | Sets the payload installation directory (default `~/.local/share/lctk`). |
| `LCTK_ROS_DISTRO` | Selects the ROS distribution explicitly. |
| `LCTK_NO_DOWNLOAD` | Set to `1` to disable automatic payload downloads. |
| `LCTK_PREFIX` | Uses an existing LCTK install space, such as a source build's `install/`, without downloading or checking its version. |

After installing the payload, see [Projects](./projects.md) for the `lctk` workflow.
