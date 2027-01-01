# Contributing to LCTK

Start with the [Contributing chapter](book/src/developer-guide/contributing.md) for the current branch, issue, build, and review workflow. [AGENTS.md](AGENTS.md) records the repository's domain vocabulary, coding conventions, and known environment issues.

## Project Structure

The [Architecture chapter](book/src/developer-guide/architecture.md#package-responsibilities) maps packages under `rust/` and `ros/` to the responsibilities they own. The book is under `book/`, design records are under `docs/`, and shipped calibration sessions are under `sessions/`.

## ROS 2 Node Details

To trace the graph from YAML through node parameters and remappings, see [Architecture](book/src/developer-guide/architecture.md) and the [launch package](ros/lctk_launch/README.md). For detector behavior and diagnostics, see [Calibration Target Detection](book/src/developer-guide/target-detection.md). The [package READMEs](ros/) give standalone entry points and package-specific settings.

## Topic Naming Convention

Session device and marker names determine the calibration namespaces. For examples, use the [Quick Start](book/src/user-guide/quickstart.md#check-the-two-detection-streams) and the [two-LiDAR topic table](book/src/user-guide/multi-lidar.md#check-the-output). When handling sensor data, distinguish its ROS topic name from the frame label in its message header.

## Development Guidelines

Keep the implementation at the layer that owns the behavior. For example, Target Definitions specify geometry, Detector Tuning handles sensor conditions, and the Autoware exporter owns frame-direction and composition for its output. Follow the [coding conventions](book/src/developer-guide/contributing.md#coding-conventions) and the ROS patterns in [AGENTS.md](AGENTS.md#rclrs-patterns).

### Build System

Use `just build` at the repository root. [Build System](book/src/developer-guide/build-system.md) describes generated ROS bindings, workspace setup, and incremental development.

### Configuration Management

Use the [configuration guide](book/src/user-guide/configuration.md) for settings and the [shared configuration directory](ros/lctk_launch/config/README.md) for the shipped files. Keep recording-specific files in the session and changes to solver or detector defaults at the code that consumes them.

### Testing

Run `just test` after building. Use [Testing](book/src/developer-guide/testing.md) to select a focused case, a sample playback smoke test, or a project rendered against ground truth. When adding a suite, check that the workspace recipe reaches it.

### Debugging

Reproduce the behavior on a named session and inspect the failing node's log. See [Troubleshooting](book/src/user-guide/troubleshooting.md#find-the-log-and-the-failing-stage) for log locations and [Calibration Target Detection](book/src/developer-guide/target-detection.md#background-and-diagnostics) for current detector topics.

## Known Issues and Solutions

See [Known Issues](AGENTS.md#known-issues) for build and environment recovery. Use the [field evidence checklist](book/src/user-guide/troubleshooting.md#collect-evidence-for-a-report) when a calibration run needs investigation.

## Contributing Process

Work in a focused change branch, run the relevant checks, and explain the observed result and any verification limits when submitting the change. Keep commits descriptive and reference related issues. See [the developer checklist](book/src/developer-guide/contributing.md#choose-and-scope-the-work).
