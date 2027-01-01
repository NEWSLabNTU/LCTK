# Configuration

Start with the physical target and sensor topics, then choose detector settings for each sensor. A Target Definition describes the physical geometry and marker layout; Detector Tuning controls how a sensor finds that target.

Calibration settings are written in YAML. A [session](./sessions.md) adds a data
source and keeps run-specific files with it. If the data is already being published,
`calibrate.launch.py` also accepts a plain calibration YAML without a `data:` section.

## Required calibration settings

The example below shows a live LiDAR-camera configuration. Replace the topics, target,
and detector preset with values that match your rig. Sensor frame labels come from the
message headers at runtime; the manifest has no frame override.

```yaml
data:
  kind: live

devices:
  lidars:
    top:
      pointcloud_topic: /velodyne_points
  cameras:
    front:
      image_topic: /camera/image_raw

markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/hollow_1000_aruco_4_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/hollow_1000/velodyne.json5
    pairs:
      - [top, front]

sync:
  tolerance_ms: 100
  queue_size: 100
  drop_policy: reject_new
```

Every calibration configuration needs a `sync:` section with positive
`tolerance_ms`, positive `queue_size`, and `drop_policy` set to `reject_new` or
`drop_oldest`. These settings determine which observations are paired; tune them for
the timing and motion of your sensors and Calibration Target.

For `bag` and `live` sources, each LiDAR needs `pointcloud_topic` and each camera needs
`image_topic`. At runtime LCTK takes frame labels from the synchronized sensor message
headers. For `pcap_avi`, topics are derived from the device names and must not be
specified; generated frame labels use the LiDAR device name and the camera device name
with `_optical_frame` appended. See [Sessions](./sessions.md) for data-source settings
and validation.

## Choose the right target and detector files

Each marker entry names two different files:

- **Target Definition** (`target_config`) describes the physical Calibration Target:
  its plate, cutouts, fiducial IDs, layout, and Target Identity.
- **Detector Tuning** (`detector_config`) configures detection of that target for a
  particular LiDAR or sensor model.

Use the Target Definition that matches the physical target and its marker sheet. Use
the Detector Tuning preset intended for the LiDAR. A per-LiDAR `detector_config` can
override the marker's preset when a session pairs multiple LiDARs with one target.

The optional `aruco_detector_config` controls camera-side marker detection; it does
not define the target's marker IDs or placement. Shipped files are under:

```text
$(find-pkg-share lctk_launch)/config/targets/
$(find-pkg-share lctk_launch)/config/board/<target>/
$(find-pkg-share lctk_launch)/config/aruco/
```

### Crop box

For Detector Tuning with `detection_mode: "bbox"`, keep a recording-specific box beside the session manifest. The example below uses the shipped hollow 1000 mm Velodyne crop preset.

```yaml
markers:
  calibration_board:
    detector_config: $(find-pkg-share lctk_launch)/config/board/hollow_1000/velodyne_bbox.json5
    bbox_config: $(session-dir)/bbox.json5
```

A `bbox.json5` stores its centre and dimensions in metres in the point-cloud frame. Its quaternion is in `[x, y, z, w]` order. These are the values from the shipped sample's crop box.

```json5
{
  pose: {
    translation: [2.6, 0.0, 0.35],
    rotation: [0.0, 0.0, 0.0, 1.0],
  },
  size_xyz: [3.1, 3.94, 2.2],
}
```

For your recording, start with a box around the target in the raw point cloud. Launch with `debug_mode=true` and compare the box marker and filtered points in RViz. While the detector is running, use `ros2 node list` to find it and `ros2 param list <node>` to see the available crop parameters. For the sample, the following command sets the box length along local X at runtime.

```bash
ros2 param set /calibration/top_calibration_board/lidar_board_detector bbox_size_x 3.1
```

Keep the whole target inside the crop and watch that background surfaces do not dominate the filtered points. Record the final parameters in the session's `bbox.json5` for the next run. For `bbox_free`, choose a foreground method as described in [Calibration Target Detection](../developer-guide/target-detection.md#background-and-diagnostics). The live crop parameters are defined in the [LiDAR detector](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_board_detector/src/main.rs#L504).

### Orientation reference

Use `sensor_up_axis` to select the LiDAR sensor axis that points up in its mounting. For example, `board/solid_600/velodyne.json5` uses `z`, and the corresponding solid 600 mm Target Definition requires local `+Y` to point up. The solid estimator uses these together to choose the target's top corner. The perforated target resolves its in-plane orientation from the cutouts. Some presets still contain `initial_inplane_rotation_deg` from the previous detector. The current pose estimator chooses from the fitted square's orientation candidates, so that field has no effect. See [the target frame and estimator](../developer-guide/target-detection.md).

## Camera calibration data

The camera detector subscribes to raw `sensor_msgs/Image` by default. For direct detection on `sensor_msgs/CompressedImage`, set `transport: compressed` and give the full topic ending in `/compressed`.

```yaml
devices:
  cameras:
    front:
      transport: compressed
      image_topic: /camera/image_raw/compressed
```

For a compressed camera topic, LCTK removes `/compressed` to find the base image topic, then replaces the final component with `camera_info`. Both `/camera/image_raw/compressed` and `/camera/image_raw` therefore use `/camera/camera_info`. The publisher or bag must provide CameraInfo at the derived name. Remap the publisher or playback if it uses a different name. For pcap/AVI playback, provide a calibration file with `data.camera.info_url`.

Assisted LiDAR-camera image previews and the pairwise point-cloud overlay subscribe to raw images on the base topic. If the camera provides only compressed images, add this bridge to the live or bag session to supply the raw stream.

```yaml
data:
  kind: live
  republish:
    - from: /camera/image_raw/compressed
      to: /camera/image_raw
```

The detector can keep subscribing to `/camera/image_raw/compressed`, or you can set `transport: raw` and `image_topic: /camera/image_raw` to use the bridge output for detection as well. Keep CameraInfo available on `/camera/camera_info` in either case. The [data-source launch](./sessions.md#run-playback-and-calibration-separately) starts the bridge. Supply it separately when you launch only calibration.

## Transport reliability

Set `qos: reliable` or `qos: best_effort` on a device when needed. The [session reference](./sessions.md#topics-frames-and-reliability) shows how device settings, the session default, and bag metadata determine the subscription reliability.

## Assisted capture settings

Assisted mode works with defaults when there is no `assisted:` section. The current
defaults and their roles are:

| Setting | Default | Purpose |
|---|---:|---|
| `stability_window_s` | `1.0` | Duration used to assess whether the target is still. |
| `stability_max_translation_m` | `0.005` | Maximum translation span over that window. |
| `stability_max_rotation_deg` | `0.5` | Maximum rotation span over that window. |
| `stability_cooldown_s` | `1.0` | Minimum interval between automatic captures. |
| `novelty_position_tol_m` | `0.05` | Position tolerance for treating a placement as new. |
| `novelty_orientation_tol_deg` | `5.0` | Orientation tolerance for treating a placement as new. |
| `review_bind_host` | `127.0.0.1` | Address for the unauthenticated review page. |
| `review_port` | `8080` | Base review port; additional LiDAR-camera pairs use the next ports. |
| `review_jpeg_quality` | `80` | JPEG encoding quality for retained camera previews. |
| `review_max_previews` | `64` | Maximum retained camera previews. Older previews can be evicted while their Captures remain in the Detection Buffer. |

The review page can change the three `stability_*` values while it is running. Tune
them against your sensor's observed pose noise and review the resulting Captures;
looser settings may admit a moving target. See [Assisted Capture](./assisted-capture.md)
for the workflow and network-access warning.

## Validate and run

Validate a session before starting the graph:

```bash
just check /path/to/session
```

Run a session and its data source together:

```bash
just run /path/to/session
```

When data is already running, start only the calibration graph:

```bash
just calibrate /path/to/session/session.yaml
```

The session CLI also supports listing and scaffolding sessions; see
[Calibration Sessions](./sessions.md). For pair definitions and the multi-LiDAR
workflow, see [Multi-LiDAR Calibration](./multi-lidar.md).
