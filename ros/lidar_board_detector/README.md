# lidar_board_detector

A ROS 2 node for detecting calibration boards in point cloud data.

## Overview

This node detects solid and perforated Calibration Targets in point clouds. It publishes target observations for pairwise and joint calibration. See [Calibration Target Detection](../../book/src/developer-guide/target-detection.md) for the geometry, estimator paths, and debug topics.

## Requirements

Build with the project's [ROS 2 Humble development environment](../../book/src/developer-guide/build-system.md).

## Quick Start

```bash
# Build the node (always via just build -- see the repo root AGENTS.md)
just build

# Run the node directly (normally launched by lctk_launch's calibrate.launch.py instead)
ros2 run lidar_board_detector lidar_board_detector \
    --ros-args \
    -p target_config:=/path/to/config/targets/hollow_1000_aruco_4_v1.json5 \
    -p detector_config:=/path/to/config/board/hollow_1000/velodyne.json5
```

## ROS Topics

### Subscriptions
- `input_pointcloud` (`sensor_msgs/PointCloud2`) receives the sensor cloud. Session launch remaps it to the configured LiDAR topic.

### Publications
- `calibration_board_detections` (`vision_msgs/Detection3DArray`) publishes target poses under the node's namespace. `board_observation` supplies square and plane observations for Constellation.

## Configuration

The node reads two required, separately-scoped configuration files -- see the repo root
`AGENTS.md`'s "Calibration Sessions" → "Configuration Format" section for the full split:
- **Target Definition** (physical target geometry: plate, cutouts, fiducial layout), e.g.
  `config/targets/hollow_1000_aruco_4_v1.json5`
- **Detector Tuning** (sensor-specific ICP/RANSAC parameters; no geometry), e.g.
  `config/board/hollow_1000/velodyne.json5`

A crop-box config is required when Detector Tuning selects `detection_mode: "bbox"`. See the [crop-box example](../../book/src/user-guide/configuration.md#crop-box) for the file format and runtime parameters.

## ROS Parameters

- `target_config`: Path to the Target Definition file (required)
- `detector_config`: Path to the Detector Tuning preset file (required)
- `bbox_file`: Path to the crop-box config file (required only when `detector_config` selects
  `detection_mode: "bbox"`)

## License

MIT License
