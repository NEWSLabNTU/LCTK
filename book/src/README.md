# LCTK Documentation

LCTK helps robotics teams estimate the transforms between LiDAR and camera sensors,
and align multiple LiDARs, using observations of a physical Calibration Target.

A LiDAR point is measured in the LiDAR's own coordinate frame. To place it on a camera image, express the point in the camera frame using an **extrinsic transform**, then project it using the camera intrinsics. LCTK estimates the sensor relationship from observations of the same known target.

```mermaid
flowchart TB
    Target["Physical calibration target"]
    subgraph CameraPath["Camera processing"]
        Image["Camera images"] --> Corners["Detect marker corners"]
    end
    subgraph LidarPath["LiDAR processing"]
        Cloud["LiDAR point clouds"] --> Board["Detect target geometry"]
    end
    subgraph Calibration["Calibration and review"]
        Solve["Estimate sensor relationship"] --> Transform["Extrinsic transform"]
        Solve --> Quality["Quality assessment"]
    end
    Target -->|Observed by| Image
    Target -->|Observed by| Cloud
    Corners --> Solve
    Board --> Solve
    Intrinsics["Camera intrinsics"] --> Solve
    Transform --> Uses["Image overlay or export"]
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Image,Corners,Intrinsics camera
    class Cloud,Board lidar
    class Solve,Transform,Quality calibration
    class Target,Uses output
    style CameraPath fill:none,stroke:#8593a5
    style LidarPath fill:none,stroke:#86928d
    style Calibration fill:none,stroke:#a18f7e
```

The target's position and tilt should vary across observations. Repeating the same view can produce an estimate without giving the solver enough geometric information to constrain it well. Review the quality report and validate on separate observations.

## Choose a workflow

**Pairwise calibration** estimates one LiDAR–camera or LiDAR–LiDAR relationship at a time. Manual and assisted LiDAR–camera modes let you retain and review observations. **Constellation** combines observations from the rig in a joint solve, estimating sensor poses and clock offsets relative to a reference sensor.

```mermaid
flowchart LR
    subgraph Observations["Sensor observations"]
        L1["LiDAR observations"]
        L2["Other LiDAR observations"]
        Cam["Camera observations"]
    end
    subgraph JointSolve["Joint calibration"]
        Joint["Constellation solver"]
    end
    subgraph Results["Results"]
        Poses["Sensor poses"]
        Clocks["Relative clock offsets"]
        Report["Quality report and exports"]
    end
    L1 --> Joint
    L2 --> Joint
    Cam --> Joint
    Joint --> Poses
    Joint --> Clocks
    Joint --> Report
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class L1,L2 lidar
    class Cam camera
    class Joint calibration
    class Poses,Clocks,Report output
    style Observations fill:none,stroke:#86928d
    style JointSolve fill:none,stroke:#a18f7e
    style Results fill:none,stroke:#747c88
```

A **project** (`lctk.yaml`) describes a rig and its recordings and runs Constellation. A **session** (`session.yaml`) configures a single ROS launch and can use either solver path. Start with the demo if you want to see the pieces working first.

## Choose a task

### Try the shipped demo

Follow the [source installation steps](./user-guide/installation.md#build-from-source) and [Quick Start](./user-guide/quickstart.md) to see detections from the included LiDAR and camera recording.

### Calibrate your rig

- Use an [`lctk.yaml` project](./user-guide/projects.md) to calibrate a rig jointly with [Constellation](./user-guide/constellation.md). Start from a bag, a live rig, a raw-file pipeline, or one of the [example projects](./user-guide/projects.md#examples).
- Write a [session manifest](./user-guide/sessions.md) to run the ROS 2 launch files directly, use manual or assisted [LiDAR-camera capture](./user-guide/lidar-camera.md), or estimate a [LiDAR-to-LiDAR transform](./user-guide/multi-lidar.md). The [recorded bag walkthrough](./user-guide/lidar-camera.md#record-and-calibrate-a-bag) covers recording, capture, and export.

Use [Configuration](./user-guide/configuration.md) to select a Target Definition and Detector Tuning and to set up the camera and synchronization. See [Troubleshooting](./user-guide/troubleshooting.md) if the graph stalls or a sensor is missing.

### Review and use results

Use the [Field Validation Runbook](./user-guide/field-validation.md) to review the evidence and check alignment on your rig before [exporting to Autoware](./user-guide/autoware-export.md). The optional [Extrinsic Validation exercise](./user-guide/extrinsic-validation.md) documents a CLI for scoring held-out observations and requires a separate implementation.

## Requirements

The source setup uses Ubuntu 22.04 LTS and ROS 2 Humble. For source and pip setup options, see [Installation](./user-guide/installation.md).
Choose a Target Definition that matches the physical Calibration Target used by the rig.
The shipped examples use different targets and sensors, so no single board or sensor
setup is universal.

## Developer Guide

For architecture, building, testing, and contributing, see the
[Developer Guide](./developer-guide/architecture.md).
