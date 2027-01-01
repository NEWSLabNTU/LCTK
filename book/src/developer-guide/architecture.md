# Architecture

LCTK calibrates sensor frames from observations of a shared Calibration Target. Rust libraries implement target geometry and point-cloud processing. Rust and Python ROS packages handle observations, calibration, and review. A target's identity travels with its observations so that geometry from one target cannot silently be interpreted as another.

## Main data flow

The pairwise LiDAR-camera pipeline starts with ROS 2 sensor topics from bag playback or live sensor publishers. The LiDAR and camera detectors feed the solver, and the solved transform feeds the visual overlay.

```mermaid
%%{init: {"flowchart": {"nodeSpacing": 24, "rankSpacing": 34, "padding": 9, "subGraphTitleMargin": {"bottom": 12}}}}%%
flowchart TB
    Bag["ROS bag"] --> Player["lctk_bag_play"]
    Player --> Topics["ROS 2 sensor topics"]
    Live["Live sensor publishers"] --> Topics

    subgraph Lidar["LiDAR processing"]
        Cloud["PointCloud2"] --> Board["lidar_board_detector"]
        Board -.-> Debug["Detector diagnostics<br/>debug/plane_marker<br/>debug/final_board_pose"]
    end

    subgraph Camera["Camera processing"]
        Image["Raw or compressed image"] --> Aruco["aruco_locator"]
        Info["CameraInfo"] --> Aruco
    end

    subgraph Calibration["Calibration and visualization"]
        Solver["lidar_to_camera_solver"] -->|extrinsic_transform| Overlay["pointcloud_image_overlay"]
        Overlay -->|"/calibration/pointcloud_overlay"| RViz["RViz image display"]
    end

    Topics --> Cloud
    Topics --> Image
    Topics --> Info

    Board -->|calibration_board_detections| Solver
    Aruco -->|aruco_detections| Solver
    Info --> Solver
    Cloud --> Overlay
    Image -->|"Raw image"| Overlay
    Info --> Overlay
    Board -.->|plane_inliers| Overlay

    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef diagnostic fill:#4b5058,stroke:#747c88,color:#fff

    class Cloud,Board lidar
    class Image,Info,Aruco camera
    class Solver,Overlay,RViz calibration
    class Debug diagnostic
    style Lidar fill:none,stroke:#86928d
    style Camera fill:none,stroke:#8593a5
    style Calibration fill:none,stroke:#a18f7e
```

The topic names depend on the session. The solver synchronizes the two detection streams through `lctk_sync` and uses `CameraInfo` to recover the Camera-Frame Board Pose from the observed corners. With the overlay enabled, the viewer projects the original point cloud onto the raw camera image using the solved transform and camera intrinsics. It can highlight available plane inliers. The dashed arrows show optional evidence and diagnostic outputs. [Demo topics and RViz setup](../user-guide/quickstart.md) · [Detector diagnostics](./target-detection.md#background-and-diagnostics)

A session manifest selects the input and supplies the configuration for the Node Plan. For a bag, `lctk_bag_play` replays the recorded topics. For live inputs or externally managed playback, the graph subscribes to existing publishers. The session can start an image bridge to provide a raw topic for the overlay when only compressed images are available. The bundled PCAP/AVI demo supplies the same types of sensor topics through its playback drivers. An `lctk.yaml` project generates a session manifest for each recording. [Session launch flow](../user-guide/sessions.md#run-playback-and-calibration-separately) · [Project run flow](../user-guide/projects.md#runs)

The Node Plan selects the solver path. A pairwise run starts the solvers for its configured pairs. The LiDAR-to-LiDAR solver synchronizes two LiDAR target-pose streams. A LiDAR-camera solver in manual or assisted mode also supports capture review and Detection Archive export. A Constellation run takes the detector streams and camera intrinsics into one joint solver, which estimates sensor poses and clock offsets and publishes its own TF tree. [Node Plan builder](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/lctk_launch/node_plan.py#L132) · [Joint solve flow](../user-guide/constellation.md#from-sensor-observations-to-a-joint-solve)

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

The assisted review server presents a coherent snapshot of the buffer, its quality, and the available image and point-cloud evidence. Evidence can be missing while a Capture is valid. A Detection Archive preserves the observations, solved state, and projection provenance needed for review or export. The pairwise Autoware CLI uses the saved solve in LiDAR-to-optical coordinates and owns the conversions to the sensor-kit frame. See the [capture and review flow](../user-guide/assisted-capture.md#capture-and-review) and [Exporting to Autoware](../user-guide/autoware-export.md). For the buffer and review contracts, see [ADR 0002](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0002-detection-buffer.md) and [ADR 0008](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/docs/adr/0008-revisioned-assisted-review-session.md).

## Rust and ROS 2 workspace boundary

The root Cargo workspace contains the `rust/` libraries and selected Rust ROS packages. Colcon builds the Python and launch-only packages and supplies generated ROS bindings to the Rust workspace. The `ros/conflux` submodule provides the C++ and Python synchronization dependency.

The LiDAR detector's subscription stores the latest point cloud in an `ArcSwap` slot. Its processing worker takes the latest cloud when ready, so incoming data can replace a waiting cloud while estimation is busy. Runtime crop-box controls use ROS parameters, and background warmup state has its own lifecycle. See [Calibration Target Detection](./target-detection.md) for the target frame, estimator paths, and diagnostics.

Use [Build System](./build-system.md) for the build boundary and [Testing](./testing.md) to find focused and end-to-end checks.
