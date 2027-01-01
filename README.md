# LCTK - LiDAR Camera Toolkit

LCTK estimates how LiDARs and cameras are positioned and oriented relative to one another. This relationship is called an extrinsic transform. With it, you can express points from multiple LiDARs in a common frame or project a LiDAR point cloud onto a camera image to inspect alignment. LCTK runs on ROS 2.

A sensor reports measurements in its own coordinate frame. For example, a point three metres in front of a LiDAR needs a transform before it can be placed in a camera image. LCTK estimates that position and orientation from observations of the same target.

## How calibration works

1. **Observe a known target.** Place a physical Calibration Target where the sensors can see it. The camera records images and the LiDAR records point clouds.
2. **Detect it in each sensor.** The camera detector finds ArUco marker corners; the LiDAR detector estimates the target's pose from its geometry.
3. **Solve and assess.** A solver combines timestamped observations to estimate the sensor relationship. A quality assessment helps explain how well the captured geometry constrains the estimate.
4. **Check and use the result.** Inspect alignment, validate with separate observations, and export the transform for your rig.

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

A transform can be estimated even when the observations do not constrain it well. Move and tilt the target through different positions, review the quality report, and check the result against independent data before deployment.

## Choose a calibration workflow

**Pairwise calibration** estimates one LiDAR–camera or LiDAR–LiDAR relationship at a time. In assisted LiDAR–camera mode, you retain observations and review the result in a browser.

**Constellation** jointly estimates the sensor poses and relative clock offsets for a rig. It can connect sensors through overlapping observations. A [project](book/src/user-guide/projects.md) describes the rig and its recordings for a joint run; a [session](book/src/user-guide/sessions.md) configures one ROS launch and can run either solver path. The [architecture chapter](book/src/developer-guide/architecture.md) traces the data through the system.

## Try the included demo

The source workflow uses Ubuntu 22.04 and ROS 2 Humble. Build LCTK and run the bundled LiDAR-camera recording with the commands below. For setup details and the wheel option, see [Installation](book/src/user-guide/installation.md).

```bash
git clone --recurse-submodules https://github.com/NEWSLabNTU/LCTK.git
cd LCTK
./setup.sh
just build
just check sample3-hollow-velodyne
just demo
```

The demo starts playback, calibration, and RViz. To run without RViz, use `just rviz_enabled=false demo`. From the host running the demo, open <http://localhost:8000> for launch status and <http://localhost:8080> for assisted capture review.

<a id="stopping-a-launch"></a>

Press Ctrl+C in the launching terminal to stop. If child processes remain, see the [process group instructions](AGENTS.md#known-issues).

The recording contains one Board Placement, which lets you see the detectors and solver in action. Use a separate recording with varied placements to assess an estimate for your rig. The [sample walkthrough](book/src/user-guide/quickstart.md) shows how to inspect both detection streams, read the transform, and set up the RViz displays.

Ready to work with your own recording? Continue to [Calibrate your own rig](#calibrate-your-own-rig).

## Calibrate your own rig

For both examples below, start with a ROS bag in which the sensors observe the same Calibration Target. Include the camera's `CameraInfo` along with its images and the LiDAR point clouds. Move the target through distinct positions and tilts in the sensors' shared view so the estimate has support from different viewing geometries.

### Solve the rig jointly with a project

An `lctk.yaml` project describes the rig, its Calibration Targets, and its recordings. `lctk init --from-bag` drafts a project from the bag's topics, and `lctk run` starts a joint Constellation solve. In a terminal with ROS and the LCTK workspace sourced, replace `/path/to/bag` with your recording's directory.

`play_launch` 0.46.0 misreads the Constellation graph parameter and can stop the solver at startup. For `lctk run`, use a build that includes the [upstream parameter fix](https://github.com/nano-ros-project/play_launch/pull/476), such as a [recent nightly](https://github.com/nano-ros-project/play_launch/releases).

```bash
mkdir -p ~/calib/my-rig-project
cd ~/calib/my-rig-project
lctk init --from-bag /path/to/bag
# Edit lctk.yaml to confirm the sensor topics, LiDAR model, and Target Definition.
lctk plan
lctk run
```

Review the resolved inputs and fix any gaps reported by `lctk plan` before running. After the solve, read the verdict in `runs/latest/report.md` before using the rig transforms in `runs/latest/transforms.yaml`. To work with more recordings or live sensors, see the [Projects guide](book/src/user-guide/projects.md). If the report flags weak coverage or clock offsets, see [how to collect observations for a joint solve](book/src/user-guide/constellation.md#capturing-well).

### Run a pairwise calibration with a session

A `session.yaml` manifest configures the ROS 2 launch directly. This LiDAR-camera example starts from a bag-based template. From the checkout root, create the session, then edit `session.yaml` to set the bag path, sensor topics, image transport, Target Definition, and Detector Tuning for your rig. The template's recording is omitted when the session is copied.

```bash
just new ~/calib/my-session solid600-handheld-vlp
# Edit ~/calib/my-session/session.yaml for your rig and recording.
just check ~/calib/my-session
just solver_mode=assisted enable_judge=false run ~/calib/my-session
```

Open <http://localhost:8080> to review retained observations and the Quality Verdict as the bag plays. The [recorded bag walkthrough](book/src/user-guide/lidar-camera.md#record-and-calibrate-a-bag) covers manifest settings, capture review, and export. For two LiDARs, follow the [Multi-LiDAR Calibration guide](book/src/user-guide/multi-lidar.md).

### Validate and export

Check the candidate transform against independent observations before deployment. Follow the [Field Validation Runbook](book/src/user-guide/field-validation.md), then use the [Autoware export guide](book/src/user-guide/autoware-export.md) if you need to update a sensor-kit configuration.

## Finding your way around

| Location | Start here for |
|---|---|
| [book/](book/src/SUMMARY.md) | Installation, calibration walkthroughs, troubleshooting, and developer guides |
| [rust/](rust/) | Rust libraries for target geometry, detection, and point-cloud processing |
| [ros/](ros/) | ROS 2 nodes, solvers, launch system, project command, and exporters |
| [sessions/](sessions/) | Shipped session configurations and example recordings |
| [docs/](docs/) | Design specifications and architecture decisions |
| [AGENTS.md](AGENTS.md) | Project vocabulary, development conventions, and known issues |

## Develop and contribute

From the repository root, use `just build`, `just test`, and `just lint` to build and check your changes. See [CONTRIBUTING.md](CONTRIBUTING.md) for the contribution workflow.

### Using direnv (optional)

To load the ROS environment automatically when you enter the checkout, install direnv and add the hook for your shell.

```bash
sudo apt install direnv
```

For Bash, add this line to `~/.bashrc`.

```bash
eval "$(direnv hook bash)"
```

For Zsh, add this line to `~/.zshrc`.

```zsh
eval "$(direnv hook zsh)"
```

Open a new terminal, enter the checkout, review `.envrc`, then allow it to load the ROS setup and the workspace overlay when they are available.

```bash
direnv allow .
```

For manual setup, run these commands in each terminal from the checkout root after building.

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## Read more

- Find the chapter for your task in the [LCTK book](book/src/README.md).
- Adapt the target, detector settings, and sensor topics to your rig. [Configuration](book/src/user-guide/configuration.md)
- Trace missing detections or a stalled run from inputs to the solver. [Troubleshooting](book/src/user-guide/troubleshooting.md)
- Build the workspace, run focused checks, and exercise playback after a change. [Build System](book/src/developer-guide/build-system.md) · [Testing](book/src/developer-guide/testing.md)
