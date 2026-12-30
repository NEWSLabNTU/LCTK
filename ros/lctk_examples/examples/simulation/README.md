# simulation

A rig with known ground truth: `constellation render` simulates two lidars and two
cameras watching a walked solid 600 mm board, writes a rosbag2 recording, the true
poses (`truth.json`) and an `lctk.yaml` beside them. No hardware or data needed.

```bash
ros2 run lctk_constellation constellation render --out sim \
    --target $(ros2 pkg prefix lctk_launch)/share/lctk_launch/config/targets/solid_600_aruco_1_v1.json5
lctk --project sim run
ros2 run lctk_constellation constellation score sim/runs/latest/solution.json sim/truth.json
```

## What a run prints

A run takes about four minutes. On an unloaded machine every sensor lands within
about 0.2 degrees and 20 mm of the truth, with clock offsets inside three sigma:

```
verdict: usable with warnings
    - edge left_camera - right_camera: collinear board positions: walk a curve, not a line
...
  front_lidar   0.044 deg  2.7 mm  offset error -9.6 ms (sigma 4.0)  (within 3 sigma)
  left_camera   0.059 deg  5.8 mm  offset error -8.4 ms (sigma 3.7)  (within 3 sigma)
  right_camera  0.098 deg  6.4 mm  offset error -7.6 ms (sigma 4.2)  (within 3 sigma)
```

On a heavily loaded machine detectors skip frames, and the result degrades (#170).

`just test-examples` runs this as an acceptance test.

This directory holds only this README: the project itself is what `render` writes.
