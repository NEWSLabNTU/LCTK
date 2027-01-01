# LiDAR-Camera Calibration

A transform relates the sensor coordinate frames so LiDAR points can be projected onto the image. Camera intrinsics describe the camera itself; the extrinsic transform describes the relationship between sensors.

LCTK estimates the transform between a LiDAR frame and a camera frame by observing the same Calibration Target in both sensors. Use [Quick Start](./quickstart.md) for the included sample, or [Record and calibrate a bag](#record-and-calibrate-a-bag) for a complete example with your own rig. Run the `just` commands in this guide from the root of a [source checkout](./installation.md#build-from-source).

## Before you run

- Mount or hold a Calibration Target that matches the selected Target Definition, including its marker layout and orientation.
- Ensure the camera and LiDAR have overlapping views of the target and usable timestamps.
- Check that the session names the correct sensor topics, target, and sensor-specific Detector Tuning. Frame labels come from sensor message headers at runtime. See [Sessions](./sessions.md) and [Configuration](./configuration.md).
- For a bag, make sure the recording is available where the manifest expects it.

Validate the session before starting the graph.

```bash
just check /path/to/session
```

## Run and capture

For a live rig, start the sensors first. For a bag or pcap/AVI recording, the session launch starts playback as well. Run assisted capture with `enable_judge=false` for a new rig. The optional judge reads the ground truth configured by its own launch file, which the session manifest does not override. [Judge launch settings](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/launch/calibration_judge.launch.xml#L17)

```bash
just solver_mode=assisted enable_judge=false run /path/to/session
```

The launch status page is at <http://localhost:8000>; open assisted review at <http://localhost:8080>. With a live rig:

1. Move the target through different positions and tilts within both sensors' view.
2. Pause at each placement so the system can capture synchronized observations while the target is still.
3. Review the retained Captures and remove those with blurred or occluded evidence.
4. Read the Quality Verdict to assess how strongly the collected geometry constrains the estimate. Validate alignment independently before deploying the transform.

If you prefer to choose each Capture yourself, use manual mode and the interactive controller.

```bash
just solver_mode=manual enable_judge=false run /path/to/session
```

Start the controller in another terminal.

```bash
just extrinsic-solver-controller
```

The controller exposes the capture-buffer operations for the running solver. The assisted and manual workflows are described in more detail in [Assisted Capture](./assisted-capture.md) and the [Field Validation Runbook](./field-validation.md). The optional [Extrinsic Validation exercise](./extrinsic-validation.md) documents held-out reprojection scoring for workspaces with a separate implementation.

## Inspect the transform and visualize the fit

The output topic is derived from the sensor names in the session.

```text
/calibration/<lidar>_<camera>/extrinsic_transform
```

The sample session publishes `/calibration/top_front_center/extrinsic_transform`. Find the name for your session with `ros2 topic list`, then replace the sample topic in the command below.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /calibration/top_front_center/extrinsic_transform
```

The `just` run commands enable the point-cloud overlay and RViz by default. Add an Image display for `/calibration/pointcloud_overlay` if the selected layout lacks it. With direct `ros2 launch`, pass `enable_overlay:=true`. The transform's parent is the LiDAR frame and its child is the camera optical frame for this workflow. Confirm both against the observed message headers and check alignment over multiple placements and on independent data. [Transform direction test](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_to_camera_solver/test/test_transform_direction.py#L91)

For an example that ties the settings to observations, the shipped demo pairs the hollow 1000 mm target with `hollow_1000/velodyne_bbox.json5` and a session-local crop. Its [Quick Start](./quickstart.md#check-the-two-detection-streams) gives the exact detection and transform topics. For your rig, start by checking that the filtered LiDAR view contains the target's plane and rims and that the detected image corners match the physical fiducials. If both streams look plausible but the overlay shifts with target motion, check timestamp alignment and CameraInfo before adjusting the extrinsic.

## Choosing settings

Use a Target Definition that matches the board geometry and select Detector Tuning for that target and LiDAR model. For a `bbox` preset, the session also needs a crop box measured for that recording. A `bbox_free` preset runs without one.

The camera detector accepts raw or compressed images. Assisted image previews and the pairwise overlay use the raw base topic. See [camera inputs](./configuration.md#camera-calibration-data) for transport, republishing, and CameraInfo, and [Configuration](./configuration.md) for target and detector settings.

## Record and calibrate a bag

This example uses a solid 600 mm Calibration Target that matches `solid_600_aruco_1_v1.json5`, a Velodyne LiDAR, and a camera that publishes compressed images. If the board dimensions or marker layout differ, use a matching Target Definition. Use Detector Tuning for your sensor, such as `solid_600/seyond.json5` for a Seyond Falcon. The shipped solid-600 presets are experimental starting points and require independent checks on your rig.

### Record the sensors and board placements

Start the camera and LiDAR drivers. In a terminal with ROS 2 sourced, use `ros2 topic list -t` to find the point cloud, compressed camera image, and CameraInfo topics. Replace the example names with your rig's topics. Check the LiDAR and camera optical frame labels in the messages and keep them for transform verification and export.

```bash
ros2 topic list -t
ros2 topic echo /velodyne_points --once --field header.frame_id
ros2 topic echo /camera/image_raw/compressed --once --field header.frame_id
```

The example's raw image topic is `/camera/image_raw`, so LCTK expects CameraInfo at `/camera/camera_info`. Record CameraInfo along with the compressed image and point cloud.

```bash
mkdir -p ~/calib/lab1/session
ros2 bag record -o ~/calib/lab1/bag \
    /velodyne_points \
    /camera/image_raw/compressed \
    /camera/camera_info
```

Once recording starts, keep the board out of the LiDAR's view for at least two seconds and until the recording contains at least 20 empty-scene LiDAR frames. The solid-600 presets use 20 frames to build the background model.

Move the board into the shared view of both sensors. Hold it still for about four seconds per Board Placement, with the markers visible to the camera and the board unobstructed for the LiDAR. Aim for at least ten distinct placements spanning about 1.5 m in depth, 1 m laterally, and 20 degrees in board-normal variation. Vary yaw and pitch to change the board normal. These are collection targets. Assisted capture evaluates stillness and novelty during replay, so a four-second hold alone does not guarantee a Capture.

Stop the recorder with Ctrl+C, then check the topics and message counts.

```bash
ros2 bag info ~/calib/lab1/bag
```

Stop the live drivers before playback so the graph receives only the recorded messages. Frame labels can also be checked with `ros2 topic echo` during replay. `ros2 bag info` reports topic names, types, and counts.

### Configure and run assisted calibration

Save this as `~/calib/lab1/session/session.yaml`. The bag path is relative to the session directory. If you changed the recording's topic names, update the device and bridge entries to match.

```yaml
name: lab1
description: Assisted LiDAR-camera calibration from a recording

data:
  kind: bag
  path: $(session-dir)/../bag
  republish:
    - from: /camera/image_raw/compressed
      to: /camera/image_raw

devices:
  lidars:
    top:
      pointcloud_topic: /velodyne_points
  cameras:
    front:
      image_topic: /camera/image_raw

markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/solid_600_aruco_1_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/solid_600/velodyne.json5
    pairs:
      - [top, front]

sync:
  tolerance_ms: 100
  queue_size: 100
  drop_policy: reject_new

assisted:
  review_archive_path: $(session-dir)/out/detections.json
```

Validate the manifest and inspect the timestamp checks from the repository root. If the check reports too few messages, confirm the topics and record a longer bag. If it reports clock offset or drift, correct the sensor clock setup and record again.

```bash
just check ~/calib/lab1/session
```

Run assisted capture on the recording.

```bash
just solver_mode=assisted enable_judge=false run ~/calib/lab1/session
```

The session launches the bag player and the compressed-to-raw bridge. To help retain the opening background frames, the player waits up to 60 seconds for subscribers on the point cloud and the bridge's compressed input. If it warns about missing subscribers and plays anyway, check the topic names and verify the expected endpoints before replaying.

Leave `qos` unset unless you need an override. The session uses recorded reliability where available and defaults to BEST_EFFORT for topics without recorded reliability, including the bridge's raw output. [Session topics, frames, and reliability](./sessions.md#topics-frames-and-reliability)

If you use external playback, declare `data.kind: live` and keep `data.republish` when the session should launch the bridge. Start the graph and bridge before replay. Use `ros2 topic info <topic> --verbose` to verify that the LiDAR detector, bridge, ArUco locator, and solver subscribe to the point cloud, compressed image, raw image, and CameraInfo respectively. A subscriber count can include RViz. Compare the input topics and their offered reliability with the bag metadata when troubleshooting an externally played recording.

### Review and export

Open assisted review at <http://localhost:8080>. Review Captures and the Quality Verdict using the checks in [Run and capture](#run-and-capture). Once the detection set is ready, choose **Export archive** to save it to `~/calib/lab1/session/out/detections.json`.

Follow [Field Validation](./field-validation.md) to verify alignment on independent observations from the rig. For Autoware, use the archive with a working copy of the vehicle's existing calibration YAML and preview the update with `--dry-run`. The exporter uses the archive's Solved Estimate. Choose a LiDAR entry that represents the point cloud's frame and a camera-link entry for Autoware, which may differ from the optical frame in the camera messages. [Exporting to Autoware](./autoware-export.md#preview-the-entry)
