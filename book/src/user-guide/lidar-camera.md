# LiDAR-Camera Calibration

LCTK estimates the transform between a LiDAR frame and a camera frame by observing
the same physical Calibration Target in both sensors. Use the
[Quick Start](./quickstart.md) for the included sample; this guide covers a rig or
recording of your own.

## Before you run

- Mount or hold a Calibration Target that matches the selected Target Definition,
  including its marker layout and orientation.
- Ensure the camera and LiDAR have overlapping views of the target and usable
  timestamps.
- Check that the session names the correct sensor topics, target, and sensor-specific
  Detector Tuning. Frame labels come from sensor message headers at runtime. See
  [Sessions](./sessions.md) and
  [Configuration](./configuration.md).
- For a bag, make sure the recording is available where the manifest expects it.

Validate the session before starting the graph:

```bash
just check /path/to/session
```

## Run and capture

For a live rig, start the sensors first. For a bag or pcap/AVI recording, the session launch starts playback as well. Run assisted capture with `enable_judge=false` for a new rig. The optional judge reads the ground truth configured by its own launch file, which the session manifest does not override. [Judge launch settings](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/launch/calibration_judge.launch.xml#L17)

```bash
just solver_mode=assisted enable_judge=false run /path/to/session
```

The launch status page is at <http://localhost:8000>; assisted review is at
<http://localhost:8080>. In the review page, move the target through several distinct
positions and tilts, pausing at each one. The system captures synchronized observations
when it considers the target still and in a new placement. Review the evidence, remove
captures that are blurred, occluded, or otherwise unsuitable, and assess the current
estimate and Quality Verdict before using it. The verdict describes how strongly the
collected geometry constrains the estimate; it is not a physical validation of the rig.

If you prefer to choose each capture yourself, use manual mode and the interactive
controller:

```bash
just solver_mode=manual enable_judge=false run /path/to/session
```

In another terminal:

```bash
just extrinsic-solver-controller
```

The controller exposes the capture-buffer operations for the running solver. The assisted and manual workflows are described in more detail in [Assisted Capture](./assisted-capture.md) and the [Field Validation Runbook](./field-validation.md). The optional [Extrinsic Validation exercise](./extrinsic-validation.md) documents held-out reprojection scoring for workspaces with a separate implementation.

## Inspect the transform and visualize the fit

The output topic is derived from the sensor names in the session:

```text
/calibration/<lidar>_<camera>/extrinsic_transform
```

For example, the sample session publishes
`/calibration/top_front_center/extrinsic_transform`. Inspect your session's concrete
name with `ros2 topic list`, then read the transform (replace the sample topic if
needed):

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 topic echo /calibration/top_front_center/extrinsic_transform
```

The `just` run commands enable the point-cloud overlay and RViz by default. Add an Image display for `/calibration/pointcloud_overlay` if the selected layout lacks it. With direct `ros2 launch`, pass `enable_overlay:=true`. The transform's parent is the LiDAR frame and its child is the camera optical frame for this workflow. Confirm both against the observed message headers and check alignment over multiple placements and on independent data. [Transform direction test](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_to_camera_solver/test/test_transform_direction.py#L91)

For an example that ties the settings to observations, the shipped demo pairs the hollow 1000 mm target with `hollow_1000/velodyne_bbox.json5` and a session-local crop. Its [Quick Start](./quickstart.md#check-the-two-detection-streams) gives the exact detection and transform topics. For your rig, start by checking that the filtered LiDAR view contains the target's plane and rims and that the detected image corners match the physical fiducials. If both streams look plausible but the overlay shifts with target motion, check timestamp alignment and CameraInfo before adjusting the extrinsic.

## Choosing settings

Target geometry belongs in the Target Definition. Detector Tuning is selected for the
target and LiDAR model; do not reuse a preset just because its filename looks similar.
For a `bbox` preset, the session also needs a crop box measured for that recording. A
`bbox_free` preset does not use one.

The camera detector accepts raw or compressed images. Assisted image previews and the pairwise overlay use the raw base topic. See [camera inputs](./configuration.md#camera-calibration-data) for transport, republishing, and CameraInfo, and [Configuration](./configuration.md) for target and detector settings.
