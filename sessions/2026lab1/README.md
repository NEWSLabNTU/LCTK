# 2026lab1

The 2026 lab exercise: a six-placement LiDAR-camera calibration with the solid
600 mm target, run in assisted mode.

**No recording ships for this rig.** `data.kind` is `live`: the sensors are expected
to be publishing already, so the topics below are stated rather than derived.

| | |
|---|---|
| Data | `live` |
| LiDAR | device `top`, `/sensing/lidar/iv_points` |
| Camera | device `front`, `/sensing/camera/zedxm/rgb/color/rect/image` |
| Target | solid 600 mm, one ArUco marker (`solid_600_aruco_1_v1`) |
| Detector | `solid_600/robin.json5` |
| Sync window | 50 ms |

Assisted mode saves its archive to `out/detections.json` in this directory. The
stillness limits (120 mm, 8 deg) are the ones measured for a hand-held solid 600 mm
board in `solid600-handheld-seyond`.

Run it with `just solver_mode=assisted run 2026lab1` and open the review page on
`http://localhost:8080`.
