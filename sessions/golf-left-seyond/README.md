# golf-left-seyond

The 2026 golf cart's sensor kit: the **Seyond Falcon** against the **left camera**, using the
solid 600 mm target.

**No recording ships for this rig.** `data.kind` is `live`: the sensors are expected
to be publishing already, so the topics below are stated rather than derived.

| | |
|---|---|
| Data | `live` |
| LiDAR | device `seyond_lidar`, `/sensing/lidar/falcon/iv_points` |
| Camera | device `front_center`, `/sensing/camera/left/image_raw` |
| Target | solid 600 mm, one ArUco marker (`solid_600_aruco_1_v1`) |
| Detector | `solid_600/seyond.json5` |
| Sync window | 20 ms |

The kit has two LiDARs (VLP-32C and Seyond Falcon) and three cameras (left, right,
ZED). The six `golf-*` sessions calibrate every LiDAR-camera pair. Chaining each
camera's two results gives three VLP-32C-to-Falcon transforms, which are averaged;
the VLP-32C is the `sensor_kit_base_link` reference.

This session also carries the Autoware export settings (`export_camera_frame:
zed_camera_base_link`, `export_lidar_frame: velodyne`). Set
`export_autoware_target` to your own `sensor_kit_calibration.yaml` before
using the Autoware button.

To calibrate against a recording of this rig instead, copy the session
(`just new my-rig golf-left-seyond`) and change `data:` to `kind: bag` with the bag's path;
the stated topics are then checked against the bag's `metadata.yaml`.
