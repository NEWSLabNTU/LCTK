# Exporting to Autoware

A calibration result is expressed in sensor frames; an Autoware sensor kit uses its own frame conventions. The exporter handles that conversion and lets you preview the proposed change.

Use `lctk_autoware_export` to add a reviewed LiDAR-camera calibration to an existing
Autoware `sensor_kit_calibration.yaml`. The tool updates one camera entry; it does not
choose or install an Autoware workspace for you.

For a Constellation result, which holds every sensor at once, use `export_joint`
instead; see [Constellation](./constellation.md#exporting-to-autoware). It applies the
same frame conventions described below.

Run the ROS commands below from a terminal with the ROS and LCTK workspace sourced:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## Save a Detection Archive

In assisted mode, set `assisted.review_archive_path` in the session before launch, then
choose **Export archive**. In manual mode, call the running solver's dump service.
This example uses the shipped sample pair; replace the namespace with your session's
LiDAR and camera names:

```bash
ros2 service call \
  /calibration/top_front_center/lidar_to_camera_solver/dump_detections \
  lctk_interfaces/srv/DumpDetections \
  "{file_path: '/home/you/calib/detections.json'}"
```

The exporter accepts only version-6 Detection Archives with the supported board-frame
convention, valid Target Identity and camera-projection metadata. It checks that every
camera detection header matches the saved optical frame and that all LiDAR detection
headers use one consistent, distinct frame. Older archive versions are rejected. Use
the raw archive; do not manually invert or edit its transform.

## Preview the entry

Provide the archive, the existing sensor-kit YAML, the camera entry to create or
update, and the existing LiDAR entry used as the transform anchor:

```bash
ros2 run lctk_autoware_export export \
  --detections ~/calib/detections.json \
  --target /path/to/sensor_kit_calibration.yaml \
  --camera-frame camera0/camera_link \
  --lidar-frame velodyne_top_base_link \
  --dry-run
```

The preview prints translation and rotation values and writes nothing. The archive's
camera header names the optical frame used for the solved transform; `--camera-frame`
names the Autoware camera-link entry and may differ because the exporter applies the
existing optical-to-camera-link convention. `--lidar-frame` names the existing YAML
entry that anchors the chain and must represent the LiDAR coordinates in the archive.
The LiDAR entry must already exist under the kit frame.

The exporter uses `sensor_kit_base_link` as its default kit frame. If your YAML uses a
different root key, pass `--kit-frame <frame>` and use that frame as the parent in the
TF verification command below.

## Transform composition

With `T_A_from_B` denoting a transform that maps coordinates from frame `B` to frame `A`, the v6 Detection Archive's `transform.rvec` and `transform.tvec` encode `T_optical_from_lidar`. The exporter uses the existing LiDAR entry for `T_kit_from_lidar` and the ROS optical axes convention for `T_camera_link_from_optical`. It composes the camera-link pose under the kit frame as follows.

```text
T_kit_from_camera_link = T_kit_from_lidar
                       × inverse(T_optical_from_lidar)
                       × inverse(T_camera_link_from_optical)
```

The YAML entry stores translation in metres and fixed-axis roll, pitch, and yaw in radians. Supply the saved archive as-is so the exporter applies these conversions once.

## Write and verify

After checking the preview, run the same command without `--dry-run`:

```bash
ros2 run lctk_autoware_export export \
  --detections ~/calib/detections.json \
  --target /path/to/sensor_kit_calibration.yaml \
  --camera-frame camera0/camera_link \
  --lidar-frame velodyne_top_base_link
```

The exporter updates the six pose fields of the selected camera entry and creates a `.bak` backup next to the YAML on the first write. It uses round-trip YAML loading and dumping to retain comments, order, quotes, and unrelated entries. The serializer may change formatting. Review the diff against your original file before deploying it. Then inspect the resulting transform with the target system's normal TF tools, substituting your actual frame names.

```bash
ros2 run tf2_ros tf2_echo sensor_kit_base_link camera0/camera_link
```

For capture review and field checks before export, see the [Field Validation Runbook](./field-validation.md). For held-out reprojection scoring in a workspace with a separate evaluator implementation, see the [Extrinsic Validation exercise](./extrinsic-validation.md).

The [xacro integration test](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_autoware_export/test/test_e2e_xacro.py#L72) checks that a minimal xacro using exported YAML produces the expected camera joint transform. Use the TF check above to verify your installed Autoware configuration and frame chain.
