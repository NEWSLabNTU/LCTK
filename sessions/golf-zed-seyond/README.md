# golf-zed-seyond

The 2026 golf cart's sensor kit: the **Seyond Falcon** against the **ZED camera**, using the
solid 600 mm target.

**No recording ships for this rig.** `data.kind` is `live`: the sensors are expected
to be publishing already, so the topics below are stated rather than derived.

| | |
|---|---|
| Data | `live` |
| LiDAR | device `seyond_lidar`, `/sensing/lidar/falcon/iv_points` |
| Camera | device `front_center`, `/sensing/camera/zed/rgb/color/rect/image` |
| Target | solid 600 mm, one ArUco marker (`solid_600_aruco_1_v1`) |
| Detector | `solid_600/seyond.json5` |
| Sync window | 50 ms |

The kit has two LiDARs (VLP-32C and Seyond Falcon) and three cameras (left, right,
ZED). The six `golf-*` sessions calibrate every LiDAR-camera pair. Chaining each
camera's two results gives three VLP-32C-to-Falcon transforms, which are averaged;
the VLP-32C is the `sensor_kit_base_link` reference.

To calibrate against a recording of this rig instead, copy the session
(`just new my-rig golf-zed-seyond`) and change `data:` to `kind: bag` with the bag's path;
the stated topics are then checked against the bag's `metadata.yaml`.
