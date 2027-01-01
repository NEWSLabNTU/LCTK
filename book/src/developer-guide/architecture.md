# Architecture

LCTK calibrates sensor frames from observations of a shared Calibration Target. Rust libraries implement target geometry and point-cloud processing. Rust and Python ROS packages handle observations, calibration, and review. A target's identity travels with its observations so that geometry from one target cannot silently be interpreted as another.

## Main data flow

```mermaid
flowchart LR
    Project["Project (lctk.yaml)"] -->|"Generated manifest per recording"| Session["Session manifest"]
    Hand["Hand-authored YAML"] --> Session
    Session --> Data["Data source and image bridges"]
    Session --> Plan["Validate configuration and build Node Plan"]
    Plan -.->|"Launch and wire nodes"| Camera["ArUco locator"]
    Plan -.->|"Launch and wire nodes"| Lidar["LiDAR target detector"]
    Data -->|"Images and CameraInfo"| Camera
    Data -->|"Point clouds"| Lidar
    Camera -->|"Observed corners"| Pair["Pairwise Detection Pair Source"]
    Lidar -->|"Target poses"| Pair
    Pair --> LC["LiDAR-camera solver"]
    Pair --> LL["LiDAR-LiDAR solver"]
    Camera -->|"Corners and CameraInfo"| Joint["Constellation joint solver"]
    Lidar -->|"Board observations"| Joint
    LC -->|"Pairwise transform"| Overlay["Pairwise overlay"]
    Data -->|"Raw images and point clouds"| Overlay
    LC -->|"Manual or assisted"| Review["Detection Buffer and review"]
    Review --> Archive["Detection Archive"]
    Archive --> Export["Autoware exporter"]
    LL --> PairOut["Pairwise transforms"]
    LC --> PairOut
    Joint --> JointOut["Joint solution and TF tree"]
```

The diagram shows alternative solver paths. A pairwise run starts the solvers for its configured sensor pairs. A Constellation run starts one joint solver in their place and publishes its own TF tree. The pairwise overlay reads the solver's extrinsic topic and the original sensor streams, with plane inliers available for highlighting. It projects points onto raw camera images. See the [Node Plan builder](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/lctk_launch/node_plan.py#L132) and [Constellation guide](../user-guide/constellation.md).

## Package responsibilities

| Package | Responsibility |
|---|---|
| `lctk_project` | Resolves project recordings and topics, preprocesses raw-file pipelines when needed, and generates one Constellation session manifest per recording. |
| `lctk_launch` | Validates the YAML, resolves file paths and Transport Reliability, and builds an ordered Node Plan of parameters and remappings. The launch adapter turns that plan into ROS actions. |
| `calibration-target` and `lctk_target` | Load the same Target Definition contract in Rust and Python, including the canonical frame, fiducial geometry, and Target Identity. |
| `aruco_locator_node` and `lidar_board_detector` | Publish observed image corners and LiDAR target observations. The LiDAR node delegates candidate and pose estimation to Rust libraries. |
| `lctk_sync` | Owns Detection Pair intake for the pairwise solvers. It validates the synchronization window, handles replay epochs, checks freshness, and reports why a pair is unavailable. |
| `lidar_to_camera_solver`, `lidar_to_lidar_solver`, and `lctk_quality` | The first owns Camera-Frame Board Pose and the LiDAR-camera solve. The second solves from two LiDAR target-pose streams. The quality library assesses the geometric support for a LiDAR-camera estimate. |
| `lctk_constellation` | Builds tracks from timestamped observations and jointly estimates sensor poses, clock offsets, and target motion. Its quality and export paths operate on the joint solution. |
| `lctk_autoware_export` | Converts a validated Detection Archive or joint solution to Autoware frame conventions and composes the result with the existing sensor-kit entries. |

The data-source and calibration launch files can be used separately. The data-source half starts playback and configured image bridges. The calibration half parses the manifest, resolves modes, settings and topics, and applies the Node Plan. Frame labels for the pairwise transform come from synchronized detection headers at runtime. For the launch interfaces, see [Calibration Sessions](../user-guide/sessions.md). The configuration ownership and frame binding decisions are documented in [ADR 0007](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0007-node-plan-is-a-value.md) and [ADR 0011](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0011-sensor-headers-own-frame-binding.md).

## Capture, review, and publication

Continuous LiDAR-camera mode solves from the latest Detection Pair. Manual and assisted modes retain Captures in a Detection Buffer. Each accepted change to the buffer derives a Solved Estimate and Quality Verdict for that revision when sufficient observations remain. Publication uses the current estimate or an Adjusted Transform anchored to it. An estimate from a previous buffer revision is ineligible for publication.

The assisted review server presents a coherent snapshot of the buffer, its quality, and the available image and point-cloud evidence. Evidence can be missing while a Capture is valid. A Detection Archive preserves the observations, solved state, and projection provenance needed for review or export. The pairwise Autoware CLI uses the saved solve in LiDAR-to-optical coordinates and owns the conversions to the sensor-kit frame. See [Assisted Capture](../user-guide/assisted-capture.md) and [Exporting to Autoware](../user-guide/autoware-export.md). For the buffer and review contracts, see [ADR 0002](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0002-detection-buffer.md) and [ADR 0008](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0008-revisioned-assisted-review-session.md).

## Rust and ROS 2 workspace boundary

The root Cargo workspace contains the `rust/` libraries and selected Rust ROS packages. Colcon builds the Python and launch-only packages and supplies generated ROS bindings to the Rust workspace. The `ros/conflux` submodule provides the C++ and Python synchronization dependency.

The LiDAR detector's subscription stores the latest point cloud in an `ArcSwap` slot. Its processing worker takes the latest cloud when ready, so incoming data can replace a waiting cloud while estimation is busy. Runtime crop-box controls use ROS parameters, and background warmup state has its own lifecycle. See [Calibration Target Detection](./target-detection.md) for the target frame, estimator paths, and diagnostics.

Use [Build System](./build-system.md) for the build boundary and [Testing](./testing.md) to find focused and end-to-end checks.
