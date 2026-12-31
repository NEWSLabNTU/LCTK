# Quick Start

First complete [Installation](./installation.md). This quick start runs LCTK against
the included sample recording.

From the repository root, validate and run the sample session:

```bash
just check sample3-hollow-velodyne
just demo
```

The check confirms that the session files and configuration are available. The demo
plays the recorded LiDAR and camera data and launches the calibration graph. While it
runs, the launch status page is at <http://localhost:8000> and assisted capture review
is at <http://localhost:8080>. The demo enables RViz by default. If you are running
headless, disable it explicitly:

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

The first topic carries camera fiducial detections and the second carries LiDAR target detections. Their names come from the `front_center` camera, `top` LiDAR, and `calibration_board` entry in this sample's manifest. If either stream is missing, use [Troubleshooting](./troubleshooting.md) to check its sensor input.

Press Ctrl+C in the demo terminal to stop the run. To use your own recording or sensors, start with [Projects](./projects.md) for a joint solve or [Calibration Sessions](./sessions.md) for direct ROS launch and pairwise workflows.
