# Multi-LiDAR Calibration

The output relates the two LiDAR coordinate frames, making it possible to express their measurements in a common frame. Inspect the detections and result before using it on a rig.

LCTK estimates the transform between two LiDAR frames by observing the same
Calibration Target from both sensors at synchronized times.

## Prepare the session

The shipped example is `twolidar-vlp32-falcon`. It pairs a Velodyne VLP-32C and a
Seyond Falcon, but its rosbag is not included in the repository. Follow
`ros/lctk_sample_data/bags/README.md` to obtain the recording and place or link it at
the path declared in the session.

Before running, confirm that both sensors can see the same target, that both detector presets use the same Target Definition, and that the session's topics match the recording. The solver reads frame labels from sensor message headers. Validate the session before launching.

```bash
just check twolidar-vlp32-falcon
```

For another pair of LiDARs, create a session based on the example and update the
devices, pair, target, and detector settings. See [Sessions](./sessions.md) and
[Configuration](./configuration.md).

## Run the calibration

With the recording in place, run the session:

```bash
just run twolidar-vlp32-falcon
```

The session starts the bag and calibration graph. The `just` launch status page is at
<http://localhost:8000>. If the data is already being published or played, run only the
calibration graph:

```bash
just calibrate /path/to/session/session.yaml
```

The solver updates its published transform for each synchronized detection pair; it
does not accumulate a multi-pose capture set. Move the target through several distinct
positions and tilts while both LiDARs can see it, and compare the reported transform
across those views as a consistency check. When the values are consistent, save a
selected output message with the session and field record.

## Check the output

For `twolidar-vlp32-falcon`, the manifest names these input and detection topics.

| Device | Point cloud | Target detections |
|---|---|---|
| `top_lidar` | `/lidar/vlp32/velodyne_points` | `/calibration/top_lidar_calibration_board/calibration_board_detections` |
| `front_lidar` | `/lidar/falcon/iv_points` | `/calibration/front_lidar_calibration_board/calibration_board_detections` |

Source the workspace in a second terminal. Check for messages with a populated detection array on both topics before looking for the transform.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo --once /calibration/top_lidar_calibration_board/calibration_board_detections
ros2 topic echo --once /calibration/front_lidar_calibration_board/calibration_board_detections
```

The solver output is named from the LiDAR device names in the session:

```text
/calibration/<lidar1>_<lidar2>/lidar_to_lidar_transform
```

For the shipped session:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /calibration/top_lidar_front_lidar/lidar_to_lidar_transform
```

To capture one message while the session is running, use `--once` and copy the
result into the field record:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo --once /calibration/top_lidar_front_lidar/lidar_to_lidar_transform
```

In the output, the first LiDAR's observed frame label is `header.frame_id` and the second is `child_frame_id`. For RViz, use the session's `rviz.rviz` to see each detector's intermediate and final target geometry. Set the Fixed Frame to the first LiDAR's observed frame if your recording differs from the example layout. Add the two raw point-cloud displays from the table to compare the views through the estimated TF tree. Compare alignment across several Board Placements before selecting a transform. See the [example manifest](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/sessions/twolidar-vlp32-falcon/session.yaml) and [Troubleshooting](./troubleshooting.md).

The solver exposes `same_face_mode` as a node parameter for directly configured nodes. The session parser has no `same_face_mode` field. [LiDAR-to-LiDAR node parameters](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_to_lidar_solver/lidar_to_lidar_solver/main.py#L78)
