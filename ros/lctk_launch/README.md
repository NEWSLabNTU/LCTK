# LCTK Calibration Launch Package

This package turns a YAML calibration configuration into a Node Plan and then ROS launch actions. The [Architecture chapter](../../book/src/developer-guide/architecture.md) follows this path through detection and solving.

## Overview

Nodes are generated dynamically from a YAML calibration config (devices, markers, calibration
pairs). For a LiDAR-camera pair the generated pipeline is:

1. **aruco_locator_node**: Detects ArUco markers in camera images
2. **lidar_board_detector**: Detects calibration boards in point clouds
3. **lidar_to_camera_solver** reads synchronized Detection Pairs and solves the extrinsic in `continuous`, `manual`, or `assisted` mode.
4. **pointcloud_image_overlay**, enabled by `enable_overlay:=true`, publishes the raw image with the projected point cloud as a ROS image for viewers such as RViz.

A LiDAR-LiDAR pair instead generates a **lidar_to_lidar_solver** node consuming both
`lidar_board_detector` outputs.

With `solver_mode:=constellation`, a joint solver consumes the detector observations for the rig and publishes its own TF tree. See [Constellation](../../book/src/user-guide/constellation.md).

## Example Usage

### Basic Usage

A **session** is one directory describing one run — a `session.yaml` manifest plus the files
that belong to that recording. `session.launch.py` starts the data source the manifest
declares and then the calibration graph:

```bash
ros2 launch lctk_launch session.launch.py \
    session:=$(ros2 pkg prefix lctk_launch --share)/sessions/sample3-hollow-velodyne
```

`session:=` is always an explicit path — to the session directory or to its `session.yaml`.
There is no search path. See `book/src/user-guide/sessions.md`, and `sessions/README.md` for
the manifest format.

When the data is already flowing — a live rig, or a bag you play yourself — run only the
calibration half:

```bash
ros2 launch lctk_launch calibrate.launch.py \
    config_file:=/path/to/session.yaml
```

`config_file` is a YAML document describing sensor topics, Calibration Targets, Detector Tuning, sensor pairs, and a required `sync:` section. When given a session manifest, calibration validates its `data:` section. Playback and image bridges run from the data-source launch. Frame labels come from message headers at runtime. See the [sample manifest](../../sessions/sample3-hollow-velodyne/session.yaml) and [Configuration](../../book/src/user-guide/configuration.md).

### With Debug Logging and RViz

```bash
ros2 launch lctk_launch calibrate.launch.py \
    config_file:=/path/to/your_config.yaml \
    debug_mode:=true \
    log_level:=debug \
    enable_rviz:=true
```

### Two-LiDAR Example

```bash
ros2 launch lctk_launch session.launch.py \
    session:=$(ros2 pkg prefix lctk_launch --share)/sessions/twolidar-vlp32-falcon
```

That session's bag is gitignored — see `ros/lctk_sample_data/bags/README.md` to obtain one.

Equivalently, via the justfile: `just run <name-or-path>`, or `just calibrate
/path/to/session.yaml` for the calibration half alone (see the repo root `README.md`).

## Launch Arguments

### session.launch.py

| Argument      | Default    | Description                                                          |
|---------------|------------|----------------------------------------------------------------------|
| `session`     | (required) | Explicit path to a session directory or its `session.yaml`. No search path. |
| `rviz_config` | (empty)    | Empty means: use the session's `rviz.rviz` if it ships one, else `calibrate.launch.py`'s default. An explicit value wins over both. |

Every `calibrate.launch.py` argument below except `config_file` and `rviz_config` is declared
here with the same name and default, and forwarded.

`session_data.launch.py` takes `session` alone and launches pcap/AVI playback, the LCTK bag player, or any configured live image bridges. See [data-source rules](../../book/src/user-guide/sessions.md#choose-a-data-source).

### calibrate.launch.py

| Argument         | Default      | Description                                                                 |
|------------------|--------------|------------------------------------------------------------------------------|
| `config_file`    | (required)   | Path to the YAML calibration config                                         |
| `debug_mode`     | `false`      | Enable debug topics                                                         |
| `log_level`      | `info`       | ROS log level (debug/info/warn/error/fatal)                                 |
| `enable_rviz`    | `true`       | Launch RViz alongside the pipeline                                          |
| `rviz_config`    | `config/rviz/calibration.rviz` | Path to RViz config file                                  |
| `solver_mode`    | (empty)      | Explicit `continuous`, `manual`, `assisted`, or `constellation`. If empty, use the manifest, then the default. |
| `default_solver_mode` | `continuous` | Fallback when the manifest and the explicit launch argument omit the mode. |
| `enable_overlay` | `false`      | Launch `pointcloud_image_overlay` for visual verification (one per pair)    |
| `enable_judge`   | `false`      | Launch the calibration quality judge (one per pair)                         |

(The `just calibrate` / `just run` / `just demo` recipes pass their own defaults for several
of these — see the repo root `README.md`'s "Configuration Variables" section — which differ
from the launch file's own defaults above.)

Set sensor Transport Reliability in the manifest. Use `target_config` and `detector_config` in the YAML for per-marker configuration. See the [session guide](../../book/src/user-guide/sessions.md#topics-frames-and-reliability).

## Output Topics

The manifest's device and marker names determine the topics. See the [sample topics](../../book/src/user-guide/quickstart.md#check-the-two-detection-streams) and [two-LiDAR topics](../../book/src/user-guide/multi-lidar.md#check-the-output) for concrete examples.

## Visualization

The pairwise overlay publishes `/calibration/pointcloud_overlay` as a ROS image. Add an Image display in RViz, or use the session's layout. See the [sample RViz walkthrough](../../book/src/user-guide/quickstart.md#view-the-cloud-and-target-in-rviz).
