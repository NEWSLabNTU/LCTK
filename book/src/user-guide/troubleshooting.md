# Troubleshooting

Follow the data path in order: input topics, sensor detections, synchronized observations, then the solver and its output. This helps locate the first stage that is not producing the expected result.

Start by validating the session and checking the actual topics in the running graph.
Names depend on the devices and marker names in your manifest.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
just check sample3-hollow-velodyne
ros2 topic list
ros2 node list
```

Replace the sample session name with your own session name or path. Start with the first missing stage: check the source topic before its detector, and check both detectors before investigating synchronization or the solver. Use the sections below for the symptom you observe.

## The session will not start

- Run `just check` and fix the reported missing file, invalid setting, or topic
  mismatch before launching again.
- For a bag, confirm that `data.path` points to a rosbag2 directory containing
  `metadata.yaml`, and that the configured LiDAR and camera topics are recorded.
- For `pcap_avi`, confirm that the session's data directory contains both
  `lidar.pcap` and `video.avi`.
- For a live rig, check that publishers use the topic names in `session.yaml`. While the rig is running, inspect the headers for the actual frame labels. For example, run `ros2 topic echo --once /velodyne_points --field header` with your point-cloud topic.
- If `lctk_session check` reports stamp problems, follow its per-topic diagnostics. See [session checks](./sessions.md#create-a-session) for the live `--stamps` option.

## No camera detections

- Confirm the camera image topic has messages and the target's fiducial markers are
  visible in the image.
- Check that the manifest's camera transport matches the message type. For direct compressed detection, use `transport: compressed` and set `image_topic` to the full topic ending in `/compressed`. To use a raw topic supplied by a bridge, make sure the data-source launch or a separate process starts the bridge.
- Confirm CameraInfo is available on the topic derived from the image topic, or set
  `data.camera.info_url` for pcap/AVI playback. See [Configuration](./configuration.md)
  for the topic naming rule.
- Make sure the target's marker IDs and layout match its Target Definition.

## Camera detections arrive, but previews or the overlay are missing

With direct compressed detection, check whether raw `sensor_msgs/Image` messages also arrive on the base topic. For example, detections from `/camera/image_raw/compressed` can appear while the preview and pairwise overlay wait for `/camera/image_raw`. See [camera configuration](./configuration.md#camera-calibration-data) for the bridge and CameraInfo settings. If individual Captures lack previews while the raw stream is active, see [Assisted Capture](./assisted-capture.md#capture-and-review) for how review handles missing evidence.

## No LiDAR detections

- Confirm that the LiDAR topic is active and that the target is in the sensor's view.
- Check that `target_config` matches the physical target and `detector_config` is
  intended for that target and LiDAR.
- For a preset using `detection_mode: "bbox"`, verify `bbox_config` is measured for
  this recording and covers the target. Do not add a box for `bbox_free` presets.
- If using background subtraction, allow the configured warmup to observe the scene
  without the target before capture.

## Sensors publish, but there are no synchronized pairs

- Confirm both sensors use compatible timestamps and that both see the target at the
  same time.
- Check `sync.tolerance_ms` against the actual camera/LiDAR timing and target motion.
- For a bag, inspect its offered reliability in `metadata.yaml`. A `qos: reliable`
  subscription cannot receive from a BEST_EFFORT publisher; use the offered QoS or
  configure `best_effort` for that device.

## The estimate is unstable or the Quality Verdict is degenerate

- Capture the target at several distinct positions and tilts. Repeating one placement
  adds observations but little geometric variety.
- Review captures and remove blurred images, occlusions, or poor LiDAR detections.
- Check the physical target, Target Definition, and Target Identity agree across the
  sensors.
- Treat residuals and the Quality Verdict as evidence about the captured data, not as
  independent proof that the transform is correct. See
  [Field Validation](./field-validation.md).
- For a Constellation run, check the report for estimated frame loss. If a detector cannot keep up during bag playback, try a slower [session playback rate](./sessions.md#choose-a-data-source) or [project playback rate](./projects.md#the-files), then compare the results.

## Assisted review does not open

Assisted capture requires `solver_mode=assisted`. With the `just` launch recipes, the
review page normally uses <http://localhost:8080>. Check the solver logs for a bind
error or an already-used port. The page binds to localhost by default; see
[Assisted Capture](./assisted-capture.md) before exposing it to a network.

## A command is missing after installation

If `just` is missing after setup, open a new login shell (or log out and back in) to
load the updated command path. From the repository root, source ROS and the built
workspace:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

If a build or dependency installation is failing, see
[Installation](./installation.md). For build-system or test failures, use the
[Developer Guide](../developer-guide/build-system.md).

## Find the log and the failing stage

For a session run through `just run`, note the `Launcher log:` line in the terminal. It names the active `play_log/<run>/play_launch.log`. The corresponding `node/<name>/out` and `node/<name>/err` files separate the individual node logs. In a direct `ros2 launch` run, use the log directory reported by launch. You can set `ROS_LOG_DIR` to choose that directory.

```bash
just debug_mode=true log_level=debug run sample3-hollow-velodyne
ros2 topic list -t
```

Run the topic command in another sourced terminal and substitute your session as needed. Start with the sensor inputs. If LiDAR input arrives but `no board selected` appears in the detector log, check the crop or foreground cloud and the selector's measured value against its threshold when reported. If the log shows `target rejected`, candidate selection succeeded and pose acceptance failed. Use the [detector diagnostics](../developer-guide/target-detection.md#background-and-diagnostics) to match that message to the appropriate debug topic. If the two detectors publish populated arrays, check the solver's pair synchronization and frame or Target Identity diagnostics before changing detector settings.

## RViz opens when disabled

If RViz opens when you run `just rviz_enabled=false demo`, check `play_launch --version`. Versions older than 0.15.0 can ignore the condition on the RViz include. Run `./setup.sh --only colcon-rust` to update the launcher.

## RViz is blank or shows the wrong data

Check that RViz and the graph use the same `ROS_DOMAIN_ID`, and that `ros2 topic list -t` shows the topics configured in the displays. Set **Fixed Frame** to an available frame, starting with the LiDAR cloud's header frame. Check whether the run loaded a session layout or the shared fallback. The fallback names topics for a particular rig, so switch its displays to your actual topics. See [RViz layout selection](./sessions.md#rviz-layout) or the [sample RViz walkthrough](./quickstart.md#view-the-cloud-and-target-in-rviz).

## Collect evidence for a report

Include the session manifest, selected Target Definition and Detector Tuning, `just check` output, and the input source and session launch command. Include the bag metadata for a recording. For a running graph, capture `ros2 node list`, `ros2 topic list -t`, the relevant sensor headers, and a short log excerpt from the failing node. Separate results observed on the shipped sample from those observed on your rig.
