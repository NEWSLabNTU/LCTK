# Constellation: Multi-Sensor Joint Calibration Design

**Constellation** is the track that turns LCTK's chained pairwise solves into one
calibration graph over every sensor in a session.

Status: accepted design, being implemented. Tracking issues: Phase 1
[#1](https://github.com/NEWSLabNTU/LCTK/issues/1), Phase 2
[#9](https://github.com/NEWSLabNTU/LCTK/issues/9), Phase 3
[#17](https://github.com/NEWSLabNTU/LCTK/issues/17), Phase 4
[#23](https://github.com/NEWSLabNTU/LCTK/issues/23), Phase 5
[#27](https://github.com/NEWSLabNTU/LCTK/issues/27), Future
[#32](https://github.com/NEWSLabNTU/LCTK/issues/32).

## Goal

A vehicle or a room carries several LiDARs and cameras. LCTK should
calibrate all of them in one session: the user attaches every sensor topic,
one or more people walk around holding calibration boards, and LCTK
associates the board observations across sensors, collects and cleans the
samples, and solves every sensor transform together.

Today a session lists sensor `pairs` per marker, `node_plan` starts one
`lidar_to_camera_solver` or `lidar_to_lidar_solver` per pair, and the
calibration planner chains the pairwise results into a TF tree with a minimum
spanning tree. This design replaces the chaining with one joint solve over all
sensors, adds motion-based LiDAR-LiDAR calibration and clock-offset
estimation, and makes several boards usable at once.

## What stays

| Existing piece | Role in this design |
|---|---|
| Sessions (`session.yaml`, `data:` kinds `pcap_avi`/`bag`/`live`) | The input configuration. LCTK keeps consuming topics only; sensor drivers, hosts and clock sync stay the user's job (`live`) |
| `lctk_session check` | Grows stamp-sanity checks (below) |
| Target Definitions (`config/targets/*.json5`) | The physical board, including its size, which becomes the LiDAR identity cue |
| `aruco_locator_node`, `lidar_board_detector` | Per-sensor detectors; outputs extended, not replaced |
| `CalibrationTargetIdentity` and the L2L identity gate | Identity plumbing; extended with size-based identity |
| `lctk_sync.DetectionPairSource` (Conflux) | Generalised from two streams to N streams per board |
| `calibration_planner` | Its spanning tree becomes the initial guess of the joint solve; non-tree edges remain validation edges |
| `tf_tree_broadcaster`, `lctk_autoware_export` | Publish and export the joint result |
| `lctk_quality` (diversity, placements, residuals), `calibration_judge` | Quality metrics per edge and for the whole graph |
| Assisted review page (`review_server`, phases 10–12) | Grows into the multi-sensor review UI |

## Boards and identity

A board is a rigid target described by a Target Definition. The holder stands
behind it, so two sensors only share an observation of the **same (front)
face**, and every observing sensor must lie in front of the board plane.

- A camera reads the ArUco ids and corners.
- A LiDAR measures the board plane, its centre, normal and outline size, but
  no id.
- The in-plane rotation of a square board is not used for LiDAR-LiDAR
  calibration, so the square's symmetry does not matter.

Identity rules, checked by the session parser and `lctk_session check`:

| LiDARs in session | Rule | How a LiDAR identifies a board |
|---|---|---|
| 0 | ArUco ids unique across markers | not needed |
| 1 | ids unique; boards may share a size | match LiDAR tracks to camera-id tracks by trajectory |
| 2 or more | ids unique **and** board sizes distinct, gaps above the separation threshold | measured size |

For solid targets the rule reduces to a size gap of at least
`4 × horizontal angular step × max classification range + edge-fit margin`.
For a VLP-32C (0.2° at 10 Hz), 0.6 m and 0.9 m boards stay separable to about
14 m. Each LiDAR model gets a resolution profile; targets are the VLP-32C and
solid-state units such as the Seyond Robin-W and Falcon. Lower-resolution
LiDARs are out of scope.

With one `lidar_board_detector` per (lidar, marker), two detectors can claim
the same point cluster. Identity is **model selection**: the detector already
fits the full target model with ICP, so each candidate target is fitted to the
cluster and the best fit wins, judged per track over many frames. Size is part
of the model; a raw outline measurement is not used because it is unreliable on
hollow targets. Only clean fits vote, and a sudden worsening is treated as
occlusion. A track stays *pending* until its
identity is confident; its samples are buffered and labelled afterwards.

## Motion, not stillness, for LiDAR-LiDAR

Assisted mode captures **still**, novel placements. This design adds a
**moving** mode: the holder walks slowly (below about 0.3 m/s) through the
region two sensors share, stops to pan and tilt the board about ±30°, and
varies the height.

- Each sensor's board track is smoothed with a spline; samples are taken at
  common times from the splines instead of pairing frames. Conflux grouping
  stays for still captures, but a group needs any two or more sensors, not all
  of them; moving mode uses per-stream track buffers.
- Assisted still capture stays as an input: a still placement is a very slow
  sample.
- LiDAR-LiDAR uses board centres and **signed** normals (both sensors see the
  same face).
- Camera terms use corner reprojection in pixels; PnP poses only initialise.
- Walking fills the position spread; pan/tilt fills the normal spread and
  constrains rotation by itself. `lctk_quality.diversity` reports both.

## Time

PTP is optional (the Robin-W supports it; webcams do not). Every sensor gets
a clock-offset unknown with a tight prior when `ptp: true` and a loose one
otherwise. Offsets are initialised per edge by cross-correlating board speed
profiles (speed does not depend on the unknown rotation) and refined in the
joint solve. Offsets that drift during a session cannot be modelled; hosts
must run chrony or NTP at least, and `lctk_session check` warns on stamps in
the future and on large or drifting receive latency per topic. The reported
offsets tell the user how good their sync is.

## Joint solve

Unknowns: every sensor pose (one anchor or reference sensor fixed) and every
clock offset. Residuals: LiDAR board centres and signed normals, camera corner
reprojection, clock-offset priors, optional anchor prior; robust loss
throughout. Initialisation: speed-correlation offsets, then Kabsch on
time-aligned centres with RANSAC over time windows per edge, then the
calibration planner's spanning tree. Hypotheses that place a sensor behind
the board are discarded.

The maintained solvers are Python (OpenCV, `scipy.optimize.least_squares`
against the apt numpy and scipy), so the joint solver node and the simulator
are Python too. The joint solver is the only joint estimator in the repo:
Phase 5.3 (#143) adds its LiDAR-camera residuals to it. Prototype the joint solve on
`scipy.optimize.least_squares`; move to a Rust least-squares crate or a
custom Levenberg-Marquardt only if simulator benchmarks show it is too slow
or not robust enough. Record the decision in a spec.

Sample filters before the solve: size match, incidence within about 60° for
every observing sensor, every sensor in front of the board plane (once a
rough estimate exists), board speed below the limit (relaxed for PTP pairs),
identity resolved. This accumulation over all samples also addresses
[H-12 (#37)](https://github.com/NEWSLabNTU/LCTK/issues/37) and
[H-13 (#38)](https://github.com/NEWSLabNTU/LCTK/issues/38): no single latest pair
overwrites the estimate.

Edges between sensors that never see one face together are not forced; the
graph connects them through other sensors.

Graph-level quality: loop-closure consistency over every cycle and held-out
evaluation of the fixed joint extrinsics (ADR-0009), reported through
`lctk_quality` and scored by `calibration_judge` (#150).

## Export

`lctk_autoware_export` patches one LiDAR-camera entry today. The joint result
is exported for every sensor relative to the kit frame in one pass, keeping the
frame-convention handling in `lctk_autoware_export`, plus TF YAML, a
static-transform launch file and a URDF snippet (#15).

## Validation on real data

Simulator results gate development; real recordings gate retirement. The
joint solve must match or beat the pairwise results on the recorded
multi-sensor sessions (golf-cart two-LiDAR plus camera, `twolidar-vlp32-falcon`)
before anything pairwise is retired (#149 gates #17).

## Inputs

- LiDAR: `PointCloud2` with a per-point time field (name and mode in the
  session) so observations carry the time the board was hit.
- Camera: `Image` **or** `CompressedImage`, plus `CameraInfo`, with a
  per-camera processing rate. Raw images exceed 1 GbE across hosts; example
  sessions publish compressed images.
- Multi-host: everything streams to the LCTK machine. An example `live`
  session documents a DDS profile for large messages, a chrony example and a
  `net.core.rmem_max` snippet the user applies.
- Running detectors on sensor hosts is future work.

### Observation message (interim, #7)

The joint solver currently reads the detectors' existing outputs and adds no
message. From a LiDAR it takes `Detection3DArray`: `results[0].pose` is the board
pose in the sensor frame, its z axis is the plate normal, and the centre and
normal are derived from it. From a camera it takes `Detection2DArray`: the id is
`aruco_<n>` and `results[0..3]` hold the corners in rectified pixels. The camera
model is K from `CameraInfo` with zero distortion. That was enough for phase 2,
and the pairwise solvers were left untouched.

A dedicated `lctk_interfaces` message is still planned. It becomes necessary
once the detector reports what the existing fields cannot carry: per-detection
covariance (#152), fit residual and per-point time (#5), and size-class
identity evidence (#28). It lands with #5.

## Review UI

The assisted review page grows into a multi-sensor view: sensor graph with
per-edge stage (collecting, initialised, converged), position and normal
spread meters with guidance, live board speed and incidence, a residual
timeline with time-range rejection, and a verification view (LiDAR points on
camera images, merged clouds).

## Simulator

Test data comes from a simulator with ground truth:

- scene: rig (poses, models, intrinsics, clock offsets, PTP flags), boards
  from Target Definitions, holder trajectories (walk, pan/tilt, height,
  crossing paths);
- visibility: field of view, range, incidence, front face only, holder
  occlusion;
- two output levels: observation streams (fast tests of tracking, identity,
  association and the solve) and sensor-level `PointCloud2`/`CompressedImage`
  bags that run as `kind: bag` sessions through the full graph.

## Phases

| Phase | Tracking issue | Content |
|---|---|---|
| 1. Foundations | #1 | simulator (observation level), identity rules and LiDAR profiles in the session schema, detector output extensions, CompressedImage input, stamp checks, observation message, multi-host example |
| 2. Joint solve, one board | #9 | N-stream association, offset and Kabsch initialisation, scipy prototype, joint solver node, node_plan wiring, multi-sensor export, sensor-level simulator, graph quality (#150), field validation (#149) |
| 3. Retire pairwise solving | #17 | after #149: route or retire the pairwise solvers (still capture kept as input), planner as initialiser, docs |
| 4. Review UI | #23 | multi-sensor review page |
| 5. Multiple boards | #27 | size identity, pending tracks, single-LiDAR trajectory matching, scenarios |
| Future | #32 | remote detectors, intrinsic refinement, more LiDAR profiles, continuous-time trajectories |

## Decisions

| Decision | Reason |
|---|---|
| Sessions stay the input; sensor pipelines stay the user's | Users own drivers, hosts and clock sync |
| One joint solve instead of chained pairwise solves | Uses every sample once, cross-checks loops, connects sensors without overlap |
| LiDAR identity by target model selection | Different sizes are easy to make; the detector already fits target models, and raw outline size is unreliable on hollow targets |
| Equal sizes only with fewer than two LiDARs | Two LiDARs cannot tell equal boards apart |
| LiDAR orientation from board motion | Only centre and normal needed; square symmetry irrelevant |
| Same-face observations, signed normals | The holder blocks the back face |
| Slow motion instead of mandatory PTP | Many sensors lack PTP; offsets are estimated |
| Python joint solver and simulator; scipy first, Rust crate or custom solver if needed | The solvers are Python and scipy is already a dependency |
| Field validation gates retirement | Simulator accuracy does not prove real-data accuracy |
| Extend the assisted review page | One UI, existing sync and transport (phases 10–12) |
| Simulator for test data | Ground truth and repeatable motion scenarios |
| Phase 2 reads the existing Detection2D/3D outputs; the dedicated observation message waits for #5 | Every field the solve needed already existed; covariance and identity evidence do not, and they arrive with #5 |
| Clock offsets initialised by rigid path alignment, not speed correlation | It uses the centres and normals together, and it held up where speed profiles were too flat to correlate |
| Camera clock offsets accepted at 5 ms median, 10 ms worst case, each reported with its own sigma | Simulated camera offsets sit at about 2 ms median with rare 7-8 ms misses that no smoothing or filter change moved; a per-sensor sigma (errors stay within about 3 sigma) flags the weak ones instead of hiding them behind a flat bar |
| Each sensor weighted by noise measured from its own residuals, anisotropic in the LiDAR's ring directions, with sigmas inflated by each sensor's residual correlation time (#152, #154) | The detector's ICP covariance has no edge term and calls a solid plate's in-plane centre unconstrained, which cost 2-3x in pose error on rendered data; one isotropic sigma overweights sparse LiDARs; a fixed smoothing inflation missed slow ring-bias correlation. Measuring cut rendered pose errors from up to 19 mm to under 9 mm, all within about 1.3 sigma |
