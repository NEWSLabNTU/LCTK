# LCTK - LiDAR Camera Toolkit

LCTK estimates extrinsic transforms for LiDAR and camera rigs using a physical Calibration Target. It supports pairwise LiDAR-camera and LiDAR-LiDAR calibration, joint calibration with Constellation, and tools for capture review, visualization, and export.

## Quick Start

Use Ubuntu 22.04 with ROS 2 Humble for the source development workflow.

```bash
git clone --recurse-submodules https://github.com/NEWSLabNTU/LCTK.git
cd LCTK
./setup.sh
just build
just check sample3-hollow-velodyne
just demo
```

To see the sample's detection topics, estimate, and RViz displays, follow the [Quick Start](book/src/user-guide/quickstart.md). The sample contains one Board Placement.

## Overview

- Use an [LCTK project](book/src/user-guide/projects.md) to discover inputs, run a joint calibration with Constellation, and export the rig transforms.
- Use [Calibration Sessions](book/src/user-guide/sessions.md) for direct ROS launches and [pairwise LiDAR-camera](book/src/user-guide/lidar-camera.md) or [LiDAR-LiDAR workflows](book/src/user-guide/multi-lidar.md).
- Use [Assisted Capture](book/src/user-guide/assisted-capture.md) for browser review of retained observations, then follow [Field Validation](book/src/user-guide/field-validation.md) before deploying a transform.

## System Architecture

The [Architecture chapter](book/src/developer-guide/architecture.md) traces configuration through the Node Plan, sensor observations, solvers, and their outputs. The [Calibration Target Detection reference](book/src/developer-guide/target-detection.md) explains the shared target frame, the LiDAR estimator, and its diagnostics.

## Installation

The [source installation guide](book/src/user-guide/installation.md) describes setup steps and recovery. Run `./setup.sh --status` to inspect the environment or `./setup.sh --only ros2` to run the ROS setup step and its dependencies. For the separate distribution entry point, see [Installing with pip](book/src/user-guide/install-pip.md), including its release availability note.

## Usage

### Using Sample Data

`just demo` runs playback and calibration together. For playback alone, use `just sample-data`. The [headless walkthrough](book/src/user-guide/quickstart.md) gives the direct ROS launch command with RViz disabled.

### Configuration Variables

The [session guide](book/src/user-guide/sessions.md#run-a-session) explains the launch arguments, solver mode precedence, and playback-only and calibration-only commands. See `just --list` for current recipes and use assignments such as `solver_mode=manual` before the recipe name.

### Using Your Own Data

List the available sessions and copy a template before adapting it to the source, sensor topics, and physical target.

```bash
just sessions
just new ~/calib/my-rig seyond-left
just check ~/calib/my-rig
just run ~/calib/my-rig
```

Edit the new manifest for your rig before running the check. The [configuration guide](book/src/user-guide/configuration.md) covers Target Definitions, Detector Tuning, crop boxes, camera transport, and CameraInfo. For a rig described by `lctk.yaml`, use the [Projects guide](book/src/user-guide/projects.md).

### Visualization

`just rviz` opens the shared layout. A session can select its own `rviz.rviz`. See the [sample walkthrough](book/src/user-guide/quickstart.md#view-the-cloud-and-target-in-rviz) for configuring a cloud display, target markers, or the pairwise image overlay.

### Manual Solver Tools

For operator-selected Captures, run a LiDAR-camera session with `solver_mode=manual` and attach `just extrinsic-solver-controller`. The controller also works with assisted mode. See the [capture workflow](book/src/user-guide/lidar-camera.md#run-and-capture).

### Running and stopping a launch

The `just` launch recipes run `play_launch` in the foreground. Monitor the run at <http://localhost:8000> and stop it with Ctrl+C in the launching terminal.

<a id="stopping-a-launch"></a>
If the launch leaves child nodes behind, see [Known Issues](AGENTS.md#known-issues) for identifying and stopping the affected process group.

## Customization

The [configuration directory](ros/lctk_launch/config/README.md) contains shared Target Definitions and detector presets. Keep run-specific crop boxes, intrinsics, and layouts in the session directory. See [Build System](book/src/developer-guide/build-system.md#iterate-on-a-change) for when to rebuild.

## Troubleshooting

Use the [Troubleshooting guide](book/src/user-guide/troubleshooting.md) to follow the failing stage from sensor input through detection and solving. It covers launch logs, debug topics, and the details to collect when reporting a problem.

## Development

From the repository root, use `just build`, `just test`, and `just lint`. See [Build System](book/src/developer-guide/build-system.md) and [Testing](book/src/developer-guide/testing.md) for focused commands and integration checks.

### Using direnv (Optional)

If you use direnv, install its shell hook and review the checkout's `.envrc` before running `direnv allow .`. You can also source `/opt/ros/humble/setup.bash` and `install/setup.bash` in each development terminal.

## Contributing

See [CONTRIBUTING.md](CONTRIBUTING.md) for the contribution workflow and links to the developer guide.

## License

This project is licensed under the MIT License - see the [LICENSE](LICENSE) file for details.

## Authors

This software is created and maintained by NEWSLAB, National Taiwan University.

- Lin Hsiang-Jui (2022-)
- philly12399 (2022-2023)
