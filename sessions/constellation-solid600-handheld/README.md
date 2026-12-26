# constellation-solid600-handheld

Constellation joint calibration of three sensors at once: a VLP-32C
(`/velodyne_points`), a Seyond Falcon (`/iv_points`) and a ZED camera, from the
hand-held solid 600 mm board recordings (`newtype_1`, `newtype_2`). The same
recordings back `solid600-handheld-vlp` and `solid600-handheld-seyond`, which solve
one LiDAR-camera pair each; this session solves the whole graph, including the
LiDAR-LiDAR edge and each sensor's clock offset.

## The recording does not ship

```bash
ln -sfn /path/to/new_LCTK_board/newtype_1 sessions/constellation-solid600-handheld/bag
```

The recordings are on the lab NAS under
`dataset/2026-08-12 zed-sey-vlp-calibrations_solid-board_indoor-exp/new_LCTK_board.zip`.

## Running it

```bash
just solver_mode=constellation run constellation-solid600-handheld
```

The solver re-solves every 15 s while the bag plays and once more on shutdown. It
writes `out/constellation/solution.json`, `transforms.yaml`,
`static_transforms.launch.py`, `sensors.urdf.xacro.snippet` and every observation it
used (`observations.jsonl`), which can be re-solved offline:

```bash
ros2 run lctk_constellation constellation solve out/constellation/observations.jsonl --out out/offline
```
