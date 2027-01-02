# Constellation: Joint Multi-Sensor Calibration

Use this path when you want one consistent solution for a rig rather than a separate result for each sensor pair. Review the final report before using the resulting transforms.

Constellation calibrates every sensor in a session at once. Pairwise solvers produce one
extrinsic per LiDAR-camera or LiDAR-LiDAR pair. Constellation instead puts all of them in one
least-squares graph and solves for:

- one pose per sensor, expressed in a reference sensor;
- one clock offset per sensor, so sensors without PTP can still be combined;
- one board pose per joint sample, so a board that is walked around (not only held still)
  constrains every sensor that sees it at that moment.

A consistent TF tree comes out by construction. A camera and a LiDAR that never see the board
at the same time are still calibrated through the sensors they each share a view with.

Design: `docs/design/specs/2026-12-26-multi-sensor-joint-calibration-design.md`.
Tracking: GitHub issues labelled `T-constellation`.

## From sensor observations to a joint solve

Constellation builds timestamped tracks for each sensor and Calibration Target. It can interpolate measurements within a track to compare sensors at shared sample times while estimating their relative clock offsets. The joint solve uses the full set of samples to estimate sensor poses, clock offsets, and the target pose at each sample.

```mermaid
flowchart TB
    subgraph Inputs["Sensor observations"]
        Lidar["LiDAR BoardObservation streams"]
        Camera["Camera corners and CameraInfo"]
    end
    subgraph Joint["Joint solve"]
        Tracks["Build sensor and target tracks"] --> Samples["Build samples where tracks overlap"]
        Samples --> Solve["Fit sensor poses, clock offsets and target poses"]
    end
    Lidar --> Tracks
    Camera --> Tracks
    Solve --> TF["Rig TF tree and transform files"]
    Solve --> Quality["Quality and uncertainty report"]
    Lidar --> Archive["observations.jsonl for offline solving"]
    Camera --> Archive
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Lidar lidar
    class Camera camera
    class Tracks,Samples,Solve calibration
    class TF,Quality,Archive output
    style Inputs fill:none,stroke:#8593a5
    style Joint fill:none,stroke:#a18f7e
```

The samples share sensor pose and clock parameters, which lets an overlapping sensor link other sensors even when they never observe the target together. [Clock offsets and timestamps](#clock-offsets-and-timestamps) · [Outputs](#outputs)

## Running it

A Constellation session states its mode in the manifest, so it runs like any other:

```yaml
solver_mode: constellation
```

```bash
just run constellation-solid600-handheld
```

The same rig as an `lctk` project, runnable from any directory, is the
`handheld-solid600` example: `lctk init --example handheld-solid600` (see
[Projects](./projects.md)).

`solver_mode=` on the command line still overrides the session's choice, and
`ros2 launch lctk_launch session.launch.py session:=<path>` honours it the same way. A
session with a `constellation:` section that runs in another mode gets a warning at
launch, because that section is then ignored.

In constellation mode, `calibrate.launch.py` starts the board detectors and ArUco
locators as usual. It then starts one `constellation_solver` node **instead of** every
pairwise solver and `tf_tree_broadcaster`. The node:

1. records every board observation (`BoardObservation` from each LiDAR detector, ArUco corners
   plus `camera_info` from each camera);
2. re-solves every `solve_period_s` once `min_observations` are in, but only when new
   observations have arrived, and publishes the whole tree on `/tf_static`;
3. once no observation has arrived for `final_after_idle_s`, runs the **final solve**:
   everything seen, plus the stability check. It writes the outputs and logs one line:

   ```text
   FINAL result (usable with warnings) over 2079 observations, 664 samples, written to .../out. Stop the run now (Ctrl+C), or keep moving the board to refine it.
   ```

   with the verdict's reasons under it. With a recording, this happens about ten seconds
   after playback ends. On a live rig, it happens whenever the board leaves every
   sensor's view, and new observations start the cycle again.
4. on Ctrl+C before a final result exists (a live rig stopped mid-walk), runs the final
   solve then. Wait for it: it takes as long as any other solve, and the node is given
   three minutes before it is stopped.

Until the final solve, every written result is marked provisional.

### The `constellation:` section

Optional. Other solver modes ignore it.

```yaml
constellation:
  reference: vlp32              # sensor the others are expressed in (default: first by name)
  output_dir: $(session-dir)/out/constellation
  solve_period_s: 15.0          # seconds between live solves
  min_observations: 50          # observations before the first solve
  final_after_idle_s: 10.0      # quiet time before the final solve
  review_port: 8090             # review page; 0 turns it off
  review_bind_host: 127.0.0.1   # unauthenticated: widen deliberately
```

### Outputs

`output_dir` receives, written atomically on every solve:

| file | contents |
|---|---|
| `report.md` | the verdict first, then sensors, clock offsets, noise, edges, stability, estimated frame loss and the run's provenance |
| `solution.json` | the same as data: poses, clock offsets, uncertainties, per-edge quality, estimated frame loss, `verdict`, and `run` (session, data source, times, LCTK version, solve options, whether the result is final) |
| `transforms.yaml` | a `transforms:` list of `parent`, `child`, `translation` (m) and `rotation_xyzw` entries, one per sensor under the reference frame |
| `static_transforms.launch.py` | a launch file publishing the tree |
| `sensors.urdf.xacro.snippet` | fixed joints for a robot description |
| `observations.jsonl` | every observation recorded, for offline re-solving |

The verdict is one of `usable`, `usable with warnings` or `not usable`, with its reasons. It is `not usable` when a sensor has no usable observations or is judged to have moved between the two halves of the session. For each sensor, the stability check compares rotation and translation between the halves. A difference counts as movement when either component exceeds both its fixed threshold (0.5 degrees or 30 mm, respectively) and three times the combined uncertainty for that component. The report shows the resulting limits. Degenerate edges, weakly observed clock offsets, a sensor that fits much worse than its noise, a skipped stability check and a provisional result are warnings.

When sufficient observations are available, the report estimates each sensor's missing-frame share from gaps between its observations while tracking the target. An estimate above 20% produces a warning. A detector that cannot keep up on a loaded host is one possible cause. For a bag, try slower playback with [`data.rate` in a session](./sessions.md#choose-a-data-source) or [`calibrate.playback_rate` in a project](./projects.md#the-files), then compare the reports.

A new run never overwrites an earlier result. When the node starts, it moves the
previous result into `output_dir/previous/<when it was solved>/`, so the top-level files
are always the latest run's.

### Exporting to Autoware

`export_joint` writes every sensor of a solution into an Autoware
`sensor_kit_calibration.yaml` in one pass. One sensor that already has an entry in the
kit anchors the chain; every mapped sensor is written relative to the kit frame, and
cameras are converted from the optical frame to Autoware's `camera_link`:

```bash
ros2 run lctk_autoware_export export_joint \
    --solution sessions/<session>/out/constellation/solution.json \
    --target .../sensor_kit_calibration.yaml \
    --anchor vlp32=velodyne_top_base_link \
    --map falcon=seyond_front_base_link \
    --map zed=camera0/camera_link \
    --dry-run    # preview; drop it to write (comment-preserving, keeps a .bak)
```

See [Exporting to Autoware](./autoware-export.md) for the frame conventions.

## Capturing well

The solve is only as good as the motion it sees. In order of importance:

- **Walk a curve, not a line.** Board positions on one line leave rotation about that line
  unobserved. The report flags collinear coverage per edge.
- **Tilt and pan the board.** The plane normal constrains rotation; one orientation constrains
  little.
- **Vary speed.** Clock offset is observable only from motion. A constant-speed walk trades
  offset against translation along the walking direction.
- **Stay below the speed limit.** Without PTP, the board must move slowly enough that its
  position between two sensors' timestamps can be interpolated. The review page flags a board
  moving too fast.
- **Avoid grazing views.** Observations beyond 70° incidence are dropped.

## The review page

`http://127.0.0.1:8090` while the node runs. It shows:

- **a sensor graph** with each edge's stage (`none`, `collecting`, `degenerate`, `ok`), its
  sample count, meters for position and orientation spread, and a hint on what to capture next;
- **live board state** per LiDAR: speed (flagged above the limit) and incidence;
- **a residual timeline** per edge. Drag across a stretch to reject it (a sensor knocked, a
  wrong cluster tracked); every later solve excludes it. Rejections can be restored one by one;
- **a coverage map** of the board positions each edge shares;
- **camera overlays**: the latest frame from each camera, with every LiDAR's board inliers
  projected through the solved extrinsics. Misalignment here is the quickest sanity check;
- **a merged cloud** of every LiDAR's board inliers in the reference frame.

The page is unauthenticated. It binds `127.0.0.1` unless `review_bind_host` says otherwise, and
the node warns when it does not.

## Several boards at once

Several people can carry boards at once. Cameras tell boards apart by ArUco id; a camera that
sees several targets runs one locator per target. LiDARs cannot read ids, so every LiDAR
detector claims every target, and Constellation decides which board each cluster is:

- **by size**, from which target's model fits the cluster best, voted over a whole track rather
  than frame by frame. A track needs eight clean votes and a 75% majority.
- **by camera motion**, for boards of equal size: a LiDAR track is matched to the camera board
  track whose speed and turn rate agree. Neither depends on the sensor frame, so no extrinsic
  estimate is needed.

Where two holders cross, a track can swap boards. It is cut where the vote changes hands, and
the observations near the cut go to neither board. A track that cannot be decided is dropped,
never guessed. A wrong label would corrupt the solve; a dropped one only loses samples.

`lctk_session check` refuses sessions whose targets cannot be told apart. It also prints, per
LiDAR, the range out to which the targets' sizes stay distinguishable. Set a LiDAR's `profile`
(`vlp32c`, `falcon_k`, `robin_w`, `os1_128`) or `angular_resolution_deg` so it can work this
out.

## Clock offsets and timestamps

Each sensor's clock offset is estimated jointly unless the sensor is listed under `--ptp`
(offline) or is otherwise known to be synchronized. Offsets are only as good as the motion
allows. Check that publishers stamp correctly before blaming the solve:

```bash
ros2 run lctk_launch lctk_session check <session>                     # bags: always checked
ros2 run lctk_launch lctk_session check <session> --stamps --seconds 10   # live rigs
```

This flags stamps in the future, large latency, and clock drift.

Every estimated offset carries a 1-sigma, relative to the reference clock, in
`solution.json` (`sigma_offset_s`), in `report.md` and on the review page. In simulation the
error stays within about three sigma on most walks and five on the worst. An offset whose sigma exceeds 5 ms is
flagged as weakly observed: vary the board's speed while that sensor sees it, or synchronise
the sensor with PTP. On a flat, constant-speed walk the sigma can understate the error, so
treat a small sigma as necessary, not sufficient. Typical simulated accuracy is about 2 ms
median and under 10 ms worst case. Rigs spread over several hosts
are covered by `sessions/multi-host-example`.

## Noise model

Each sensor is weighted by its own noise, measured from its residuals after a first solve;
the solve then runs again with it. A LiDAR's board centre noise is split into across its
scan rings, along them and in depth, and its normal's tilt into across and along the rings:
a sparse spinning LiDAR is wrong mostly across its rings, a dense one hardly at all. A
camera's corner noise is measured in pixels. The sigmas also allow for errors that persist:
each sensor's residuals are checked for how long they stay correlated, and that many samples
count as one. `report.md` lists all of it under "Measured noise", and `solution.json` under
`noise`.

A bias that stays constant over a whole session does not show in the residuals, because the
extrinsic absorbs it. A sparse LiDAR on a straight walk is the usual case: its ring bias
barely changes, so its sigma comes out too small. Curve the walk and vary the distance.

`SolveOptions.lidar_noise` selects the weighting: `estimated` (the default, above),
`detector` (the covariance `lidar_board_detector` reports; its ICP covariance has no edge
term, so for a solid plate it calls the in-plane centre unconstrained and the edges' evidence
is lost) or `isotropic` (`sigma_centre` and `sigma_normal` for every LiDAR).

## Offline

The `constellation` command line re-solves recorded observations and simulates scenes with
known ground truth:

```bash
# Re-solve what a run recorded, with a stability check
ros2 run lctk_constellation constellation solve out/constellation/observations.jsonl \
    --out resolved --reference vlp32 --stability

# Combine several recordings of the same rig: one run per recording, then one solve
# over all of their observations (earlier runs are kept under out/constellation/previous/)
ros2 run lctk_constellation constellation solve \
    out/constellation/previous/<first run>/observations.jsonl \
    out/constellation/observations.jsonl \
    --out combined --reference vlp32 --stability

# Observation-level simulation (fast; for solver work)
ros2 run lctk_constellation constellation simulate --out sim.jsonl --truth truth.json --seed 3

# Sensor-level rendering: a rosbag2 recording of point clouds and images, plus truth.json
# and a session.yaml, for running the real detectors end to end
ros2 run lctk_constellation constellation render --out rendered \
    --target $(ros2 pkg prefix lctk_launch)/share/lctk_launch/config/targets/solid_600_aruco_1_v1.json5
lctk --project rendered run          # render writes an lctk.yaml beside the bag
ros2 run lctk_constellation constellation score rendered/runs/latest/solution.json rendered/truth.json
```

`--held-out N` reports cross-validated residuals. `--stability` solves each half of the session
separately and names any sensor (or the reference) that moved between them.

## Known limits

- On the newtype recordings, newtype_1's VLP-32C edges still disagree with newtype_2 and the
  combined solve by about 2°, several sigma: both are near-straight walks, so the VLP's ring
  bias is absorbed by its extrinsic (see Noise model). The stability check names it.
- Phase 3 (retiring the pairwise solvers) waits on a field recording with a curved walk (#149).
