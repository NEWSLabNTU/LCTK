# LCTK Documentation

LCTK helps robotics teams estimate the transforms between LiDAR and camera sensors,
and align multiple LiDARs, using observations of a physical Calibration Target.

## Choose a task

### Try the shipped demo

Build LCTK using the [source installation guide](./user-guide/installation.md), then follow the [Quick Start](./user-guide/quickstart.md) to see detections from the included LiDAR and camera recording.

### Calibrate your rig

- Use an [`lctk.yaml` project](./user-guide/projects.md) to calibrate a rig jointly with [Constellation](./user-guide/constellation.md). Start from a bag, a live rig, a raw-file pipeline, or one of the [example projects](./user-guide/projects.md#examples).
- Write a [session manifest](./user-guide/sessions.md) to run the ROS 2 launch files directly, use manual or assisted [LiDAR-camera capture](./user-guide/lidar-camera.md), or estimate a [LiDAR-to-LiDAR transform](./user-guide/multi-lidar.md). The [LiDAR-Camera Workshop](./user-guide/lidar-camera-workshop.md) walks through recording a bag, capturing observations, and exporting a result.

Use [Configuration](./user-guide/configuration.md) to select a Target Definition and Detector Tuning and to set up the camera and synchronization. See [Troubleshooting](./user-guide/troubleshooting.md) if the graph stalls or a sensor is missing.

### Review and use results

Use the [Field Validation Runbook](./user-guide/field-validation.md) to review the evidence and check alignment on your rig before [exporting to Autoware](./user-guide/autoware-export.md). The optional [Extrinsic Validation exercise](./user-guide/extrinsic-validation.md) documents a CLI for scoring held-out observations and requires a separate implementation.

## Requirements

The current source installation path uses Ubuntu 22.04 LTS and ROS 2 Humble. It clones
and builds the LCTK repository; see [Installation](./user-guide/installation.md).
Choose a Target Definition that matches the physical Calibration Target used by the rig.
The shipped examples use different targets and sensors, so no single board or sensor
setup is universal.

## Developer Guide

For architecture, building, testing, and contributing, see the
[Developer Guide](./developer-guide/architecture.md).
