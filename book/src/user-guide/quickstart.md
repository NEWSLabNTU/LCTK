# Quick Start

This walkthrough shows the path from a recording to detections and an estimated transform. The sample is for learning the pipeline; its single target placement is not enough to validate a rig calibration.

First [build LCTK from source](./installation.md#build-from-source). This quick start uses the repository's sample recording and `just` recipes.

## Start the sample

From the repository root, validate and run the sample session:

```bash
just check sample3-hollow-velodyne
just demo
```

The check confirms that the session files and configuration are available. The demo plays the recording and launches calibration with RViz. Its launch status page is at <http://localhost:8000> and assisted capture review is at <http://localhost:8080>. On a headless system, skip RViz with the command below. Both web pages remain available.

```bash
just rviz_enabled=false demo
```

This sample contains one Board Placement. Use it to check data and detection flow. For field validation, collect distinct placements and check the estimate on your rig.

## Check the two detection streams

From a second terminal at the repository root, source ROS and LCTK. While the demo is running, check each stream in turn. Press Ctrl+C to stop each `hz` command.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash

ros2 topic hz /calibration/front_center/aruco_detections
ros2 topic hz /calibration/top_calibration_board/calibration_board_detections
```

A running frequency means the detector is publishing messages. The first topic carries camera fiducial detections and the second carries LiDAR target detections. Messages can contain empty detection arrays, so inspect their contents to confirm that the target was found. Their names come from the `front_center` camera, `top` LiDAR, and `calibration_board` entry in this sample's manifest. If either stream is missing or its detections stay empty, use [Troubleshooting](./troubleshooting.md) to check its sensor input.

```bash
ros2 topic echo --once /calibration/front_center/aruco_detections --field detections
ros2 topic echo --once /calibration/top_calibration_board/calibration_board_detections --field detections
```

## Inspect the transform

Stop the assisted demo and restart it in continuous mode so the solver publishes from the latest valid Detection Pair without waiting for a manual or automatic Capture. Run this command from the repository root. Omit `rviz_enabled=false` to open RViz as well.

```bash
just solver_mode=continuous rviz_enabled=false demo
```

In the sourced terminal, echo one transform while the demo is running.

```bash
ros2 topic echo --once /calibration/top_front_center/extrinsic_transform
```

Read the frame labels alongside the translation and rotation: they tell you what relationship the numbers describe. The sample has parent frame `top` and child frame `front_center_optical_frame`. The message expresses the camera optical frame's pose in the LiDAR frame. It confirms the solver found an estimate from the recording. For deployment, follow the [Field Validation Runbook](./field-validation.md).

## View the cloud and target in RViz

The shared RViz layout is configured for a Seyond rig. For this sample, set **Fixed Frame** to `top`, add a **PointCloud2** display for `/sensing/lidar/top/pointcloud_raw`, and add a **MarkerArray** display for `/calibration/top_calibration_board/debug/final_board_pose`. The point-cloud overlay appears as an **Image** on `/calibration/pointcloud_overlay` when the overlay is enabled. Compare the pose marker with the board in the cloud and the projected board points with its image.

Press Ctrl+C in the demo terminal to stop the run. To use your own recording or sensors, start with [Projects](./projects.md) for a joint solve or [Calibration Sessions](./sessions.md) for direct ROS launch and pairwise workflows.
