# sample-velodyne-camera

The sample data that ships with LCTK, as a project: a VLP-32C pcap and a camera video
of a hollow 1000 mm board. The `lctk_pipelines/pcap_avi` pipeline plays both files
through the Velodyne driver and gscam once and records the result, so no ROS sensor
stack is needed.

```bash
lctk init --example sample-velodyne-camera sample && cd sample
echo "data_root: $(ros2 pkg prefix lctk_launch)/share/lctk_launch/sessions" > .lctk/local.yaml
lctk plan          # names any missing driver: velodyne_driver, velodyne_pointcloud, gscam
lctk run           # preprocesses once (about 20 s), then calibrates
lctk run           # up to date: nothing is preprocessed or solved again
```

## What a run prints

The capture holds a single board placement, which cannot constrain a calibration, so
the verdict is "not usable" by design:

```
  sample3: preprocessing with lctk_pipelines/pcap_avi ...
  ...
verdict: not usable
    - edge front_center - top: collinear board positions: walk a curve, not a line
    - edge front_center - top: board normal barely changes: pan and tilt the board
    ...
```

This example shows how raw files become a recording; `simulation` and
`handheld-solid600` show calibrations.

Only about a third of the 30 fps 1080p frames survive the trip through DDS on a busy
host, so two preprocessings of the same files can differ slightly. The cache keeps the
first, so later runs are reproducible.
