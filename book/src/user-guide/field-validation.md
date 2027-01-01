# Field Validation Runbook

Validation uses observations separate from those used to solve. Keep the sensor mounting and camera settings unchanged, then check both the reported evidence and alignment on the real rig.

Use this checklist for a real rig. A successful numerical solve is not, by itself,
proof that the transform is correct.

This runbook assumes LCTK is installed and the workspace is built. Before using direct
`ros2` commands in a new terminal, source ROS and the workspace:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## 1. Prepare and validate the session

Start from the closest session, then edit it for the actual sensors and target:

```bash
ros2 run lctk_launch lctk_session new ~/calib/my-rig \
    --from "$(ros2 pkg prefix lctk_launch --share)/sessions/seyond-left"
```

Confirm the data source, topics, camera image type, Target Definition, Detector Tuning,
and synchronization settings. Frame labels are taken from sensor message headers at
runtime. If the selected Detector Tuning uses
`detection_mode: "bbox"`, provide a crop box measured for this recording; `bbox_free`
presets do not use one. See
[Sessions](./sessions.md) and [Configuration](./configuration.md).

```bash
just check ~/calib/my-rig
```

Do not continue until the check succeeds and the required bag or live sensor topics are
available.

## 2. Start the rig and verify inputs

For a live rig, start the sensors first. For a bag-backed or pcap/AVI session, LCTK
starts the data source with the graph:

```bash
just solver_mode=assisted enable_judge=false run ~/calib/my-rig
```

The launch status page is at <http://localhost:8000> and assisted review is at <http://localhost:8080>. Use `just check` to confirm the configured inputs, and inspect the live message headers for the frames they carry. The commands below use the topic names from the `seyond-left` template. Substitute the topics and message types for your run.

```bash
ros2 topic echo --once /lidar/falcon/iv_points --field header
ros2 topic echo --once /camera/left/image_raw --field header
ros2 topic echo --once /camera/left/camera_info --field header
ros2 topic echo --once /calibration/left_camera/aruco_detections --field detections
ros2 topic echo --once /calibration/seyond_lidar_calibration_board/calibration_board_detections --field detections
```

An empty detection array means the node is receiving data but did not detect the target on that observation. Look for populated arrays while both sensors see the same target. Unsynchronized streams or a missing CameraInfo publisher can still prevent a solve after the detectors begin publishing. Follow [Troubleshooting](./troubleshooting.md) if inputs, detections, or pairs are missing.

If your workflow requires operator-selected captures, use `solver_mode=manual` and
the interactive controller instead. See the manual workflow in
[LiDAR-Camera Calibration](./lidar-camera.md).

## 3. Collect and review captures

Move the target through distinct positions and tilts in the sensors' shared view. For
assisted capture, pause at each placement and watch the page's stillness and placement
coverage feedback. For manual capture, add only synchronized observations you intend
to keep.

Review the image evidence and remove poor captures. Check the Quality Verdict as an
assessment of the current Capture set, not as a pass/fail claim about the physical
rig. Preserve the Detection Archive with the session and configuration used to create
it.

Once the review shows an estimate, echo a transform and record its parent and child labels. For the template pair, use the command below. Compare the labels with the LiDAR and camera observation headers before interpreting the values.

```bash
ros2 topic echo --once /calibration/seyond_lidar_left_camera/extrinsic_transform
```

## 4. Validate independently

Before deployment, review the transform's frame IDs and direction, compare the
projected point cloud with the camera image where available, and check the result on
observations not used to estimate it. Repeat the capture if the estimate changes
substantially when poor observations are removed or when the target is measured at
different placements.

The optional [Extrinsic Validation exercise](./extrinsic-validation.md) documents a held-out reprojection report from separately captured Detection Archives. It requires a separate evaluator implementation. The report gives geometric error and placement coverage for the fixed candidate transform.

The repository does not define universal placement counts, distances, residual limits,
or acceptable repeatability for every rig. Establish those acceptance limits for the
actual sensors and application.

## 5. Export only after review

If the downstream system is Autoware, use the raw Detection Archive with
[Exporting to Autoware](./autoware-export.md). Preview the proposed entry, check the
frame names and values, then write and verify it on the target system.

## Keep a field record

Retain the session manifest, exact Target Definition and Detector Tuning, data source
and bag metadata (if applicable), the Detection Archive, review decisions, validation
observations, and any export preview/write result. These records make the calibration
reproducible and allow later review of which physical setup it describes.
