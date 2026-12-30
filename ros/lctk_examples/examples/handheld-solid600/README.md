# handheld-solid600

Three sensors calibrated together: a VLP-32C (`/velodyne_points`), a Seyond Falcon
(`/iv_points`) and a ZED camera, from two hand-held solid 600 mm board walks around
an underground car park. Both recordings are solved together, which constrains more
than either alone.

## Data

The recordings do not ship. They are on the lab NAS under
`dataset/2026-08-12 zed-sey-vlp-calibrations_solid-board_indoor-exp/new_LCTK_board.zip`.
Unpack it and point the data root at the directory holding `newtype_1/` and
`newtype_2/`:

```bash
lctk init --example handheld-solid600 my-rig && cd my-rig
echo "data_root: /path/to/new_LCTK_board" > .lctk/local.yaml
lctk plan
lctk run
```

## What a run prints

Each recording plays through the graph in turn, then both are solved together:

```
run runs/<time>
  newtype_1: playing .../newtype_1 (review page: http://127.0.0.1:8090)
  newtype_1: provisional solve over ... observations
  newtype_2: playing .../newtype_2 ...
  solving 2 recordings together
result: runs/<time>
verdict: ...
```

On 2026-12-30 it printed, with the combined solve over 420 samples:

```
verdict: not usable
    - moved between the two halves of the session: vlp32
    - falcon clock offset weakly observed (sigma 12.6 ms)
    - zed clock offset weakly observed (sigma 13.3 ms)
```

and the loop through all three sensors closed only to 2.9 degrees and 274 mm. So this
example demonstrates the workflow, not a calibration to use.

These are near-straight walks, so expect collinear-coverage warnings, and the
stability check may name the VLP-32C: its ring bias is absorbed by its extrinsic on a
straight walk (see the Constellation guide's "Known limits"). A curved walk (#149) is
what this rig still needs.
