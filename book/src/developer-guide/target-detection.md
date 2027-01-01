# Calibration Target Detection

A Target Definition supplies the geometry shared by the LiDAR detector, camera detector, solvers, and archive tools. Detector Tuning controls how a particular LiDAR finds that geometry. The fitted pose places the target's canonical axes in the sensor frame. See [Configuration](../user-guide/configuration.md#choose-the-right-target-and-detector-files) for selecting files.

## Canonical target frame

The convention `corner_aligned_plate_center_v1` places the origin at the centre of the square plate. Its in-plane axes follow the diagonals. Drawn with positive Y up and positive Z out of the page toward the LiDAR, the named left corner is on the viewer's right. Use the axis and coordinate labels in this schematic to identify each corner.

```mermaid
flowchart BT
    Centre(("Plate centre (0, 0, 0)"))
    Top["Top (0, +R, 0)"]
    Bottom["Bottom (0, −R, 0)"]
    Left["Named left (+R, 0, 0)"]
    Right["Named right (−R, 0, 0)"]
    Normal["Toward LiDAR, out of plane"]
    Centre -->|"+Y"| Top
    Centre -->|"−Y"| Bottom
    Centre -->|"+X"| Left
    Centre -->|"−X"| Right
    Centre -.->|"+Z"| Normal
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Centre calibration
    class Top,Bottom,Left,Right lidar
    class Normal output
```

Here `R = plate side / √2`. The published target pose has the plate centre as its translation and the sensor-facing normal along its local Z axis. The estimator constructs local X as local Y crossed with local Z. Use the target-local frame when comparing published poses and the signed sensor-facing normal when reasoning about orientation.

The fiducial paper uses edge-aligned coordinates. Its positive U direction is `(+X + Y) / √2` and its positive V direction is `(−X + Y) / √2`. The `fiducial.paper_center` offset specifies the paper centre in plate coordinates. The Target Definition loader applies that mapping and supplies marker corners by ID in the camera consumer's order `[right, top, left, bottom]`. The Rust geometry contract tests check analytic projections against independent surface samples and compare both shipped targets' transformed marker corners against the same golden fixture used by the Python solver. [Canonical geometry](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/rust/calibration-target/src/lib.rs#L88) · [Geometry contract test](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/rust/calibration-target/tests/geometry_contract.rs#L113)

## From points to a pose

```mermaid
flowchart TD
    Cloud["Point cloud"]
    subgraph Selection["Candidate selection"]
        Box["bbox: crop and fit plane and square"]
        Free["bbox_free: select foreground and fit candidate planes and squares"]
        Evidence["Square and plane observation with selected points"]
    end
    subgraph Estimation["Pose estimation"]
        Estimator["TargetPoseEstimator"]
        Solid["Solid: mounting-up orientation and edge refinement"]
        Holes["Perforated: four cutout ICP hypotheses"]
    end
    Cloud --> Box
    Cloud --> Free
    Box --> Evidence
    Free --> Evidence
    Evidence --> Estimator
    Estimator --> Solid
    Estimator --> Holes
    Solid --> Result["Target pose or rejection with diagnostics"]
    Holes --> Result
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Cloud,Box,Free,Evidence lidar
    class Estimator,Solid,Holes calibration
    class Result output
    style Selection fill:none,stroke:#86928d
    style Estimation fill:none,stroke:#a18f7e
```

In `bbox` mode the node crops using the configured box and fits the plane with RANSAC or PCA according to `skip_ransac`. In `bbox_free` mode, `board-cluster-detector` selects candidate square and plane evidence using foreground extraction and geometric checks. Both paths supply a square, plane, and selected evidence points to `TargetPoseEstimator`. The selector supplies the initial evidence. The estimator applies the Target Definition's orientation reference and produces the final pose. [Candidate selection](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_board_detector/src/main.rs#L1350) · [Estimator dispatch](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/rust/calibration-target-detector/src/lib.rs#L91)

- **Solid surface.** The known square and plane constrain the pose. The supplied LiDAR up-axis lets the estimator select the corner that corresponds to the Target Definition's mounting-up reference. The shipped solid 600 mm target uses local `+Y`. Edge refinement checks how many edges have support and how that support is distributed along them. Weak edge coverage makes the in-plane centre or yaw hard to constrain. [Solid refinement](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/rust/calibration-target-detector/src/solid.rs#L141)
- **Perforated surface.** The shipped hollow 1000 mm target uses three asymmetrically placed circular cutouts. The fitted square alone leaves four possible in-plane orientations. The estimator tries four ICP hypotheses and uses the cutout geometry to distinguish them. A Good-Fit Termination ends an attempt below the residual threshold. A Stable-Pose Termination can succeed above that threshold. Reaching the iteration limit without either outcome is unsuccessful. The winning attempt still needs Structural Evidence, including inlier support, cutout-rim correspondences, and sufficient loss separation when a successful runner-up exists. [Perforated estimation](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/rust/calibration-target-detector/src/perforated.rs#L360)

A change to a target's dimensions or marker layout belongs in a Target Definition. A new sensor preset for an existing target belongs in Detector Tuning. Both can use the established ROS observation types when their geometry and orientation fit the supported target contract.

## Background and diagnostics

In `bbox_free`, `background_subtraction` builds a voxel model during `bg_warmup_frames`. Keep the Calibration Target out of view throughout warmup. With a built background, the selector searches the foreground points. When the scene or the rig moves, call the detector node's private `~/reset_background` service of type `std_srvs/srv/Empty` and repeat warmup with a clear scene. Find the node name with `ros2 node list` and use its full path in the service call. The alternative `plane_strip` removes large planes and skips background warmup. [Background state and reset](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_board_detector/src/main.rs#L864)

Start a run with `debug_mode=true` and inspect the topics under `/calibration/<lidar>_<marker>/debug/`. The detector logs a selection refusal when it cannot find candidate evidence and a target rejection when pose estimation fails after selection. Start with the topic that corresponds to the failed stage.

| Topic suffix | What to inspect |
|---|---|
| `all_points`, `filtered_points`, `bbox_marker` | The incoming cloud and the crop used in `bbox` mode. |
| `foreground_points`, `background_voxels`, `rejected_cluster` | Foreground selection in `bbox_free`. Background voxels appear after a background-subtraction model is built. |
| `plane_inliers`, `plane_marker` | The points supporting the selected plane and its visualization, where published for the selected mode. |
| `final_board_pose` | The published pose marker when the estimator accepts the evidence. |

The legacy `enable_icp_iteration_debug` parameter is ignored. Use the current selector rejection logs and target-pose diagnostics when investigating convergence or acceptance. See [Troubleshooting](../user-guide/troubleshooting.md) for checking the whole graph. [Debug publishers](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lidar_board_detector/src/main.rs#L970)
