# Calibration Sessions

Use a session when you want to configure the ROS launch directly. It is also the building block a project generates for each recording.

A session describes one calibration run, including its data source, sensors, Calibration Target, and run-specific files. Start from the closest shipped session and adapt it to your rig.

A hand-authored session can run the pairwise solvers or Constellation. A [project](./projects.md) uses `lctk.yaml` to discover topics, generate sessions for its recordings, and run Constellation with configured exports.

The `just` recipes source the workspace for you. For direct `ros2` commands in a new
terminal, source ROS and the installed workspace from the repository root:

```bash
source /opt/ros/humble/setup.bash
source install/setup.bash
```

## Session directory

```text
my-rig/
  session.yaml       # manifest
  out/               # optional run outputs
  data/              # optional recording files
  bbox.json5         # optional crop box for this recording
  camera_info.yaml   # optional camera calibration file
  rviz.rviz          # optional visualization layout
```

Keep files tied to one recording in its session directory. Shared physical target
geometry and sensor-specific detector presets are supplied separately; see
[Configuration](./configuration.md).

## Create a session

List the available sessions, then copy the closest one:

```bash
just sessions
just new ~/calib/my-rig seyond-left
```

`just sessions` shows each session's data kind, whether its recording is present on this
machine, and the first line of its description. Many shipped sessions name a recording
that is not in git; their README says where to get it.

`just new` copies the template's manifest and session-local files and starts with an empty `out/`. It skips the template's recording and tells you which key to point at your own data. The new manifest takes its `name:` from the new directory and marks its `description:` as copied. A short README names the template.

Edit `~/calib/my-rig/session.yaml` to match your data, sensors, target, and detector
settings. Validate it before running:

```bash
just check ~/calib/my-rig
```

The check validates the manifest and recording paths, reports the configured sensor topics, Target Definitions, pairs, and Constellation settings, and warns about devices in no pair. For a bag it also checks the configured device topics against the metadata and checks timestamps from the recording. Frame labels are read at runtime from sensor headers.

For a live rig, start the publishers and ask the checker to listen for five seconds. Use the direct CLI to pass `--stamps` and `--seconds`.

```bash
ros2 run lctk_launch lctk_session check "$HOME/calib/my-rig" --stamps --seconds 5
```

## Manifest example: live sensors

```yaml
solver_mode: assisted   # optional: continuous, manual, assisted or constellation

data:
  kind: live

devices:
  lidars:
    top:
      pointcloud_topic: /velodyne_points
  cameras:
    front:
      image_topic: /camera/image_raw

markers:
  calibration_board:
    target_config: $(find-pkg-share lctk_launch)/config/targets/hollow_1000_aruco_4_v1.json5
    detector_config: $(find-pkg-share lctk_launch)/config/board/hollow_1000/velodyne.json5
    pairs:
      - [top, front]

sync:
  tolerance_ms: 100
  queue_size: 100
  drop_policy: reject_new
```

## Choose a data source

| `data.kind` | Required field | Sensor topic rules |
|---|---|---|
| `live` | none | Set `pointcloud_topic` and `image_topic` to match the publishers or a configured image bridge. |
| `bag` | `path` to a rosbag2 directory with `metadata.yaml` | Set the device topics. LCTK checks them against the recording's metadata and accepts configured republish output topics. |
| `pcap_avi` | `dir` containing `lidar.pcap` and `video.avi` | Declare one LiDAR and one camera. LCTK derives the topic names from the device names and rejects explicit `pointcloud_topic` and `image_topic` settings. |

Paths belonging to the session can use `$(session-dir)`, for example
`$(session-dir)/bag` or `$(session-dir)/camera_info.yaml`. Shared installed files can
use `$(find-pkg-share lctk_launch)`. Ordinary relative paths are relative to the
process working directory.

For pcap/AVI playback, `data.lidar.model` and `data.lidar.rpm` configure the player. Use `data.camera.info_url` to supply a camera calibration file. For a live or bag source, see [camera inputs](./configuration.md#camera-calibration-data) for direct compressed detection and `data.republish` bridges.

For a bag, set `data.rate` to slow playback when the detectors cannot keep up. The default is `1.0`, and values greater than zero up to `10.0` are accepted. For example, this plays a bag at half speed.

```yaml
data:
  kind: bag
  path: $(session-dir)/bag
  rate: 0.5
```

`data.rate` applies to bag sessions. A project sets the same playback speed through [`calibrate.playback_rate`](./projects.md#the-files).

For a bag, `lctk_bag_play` waits for subscriptions to the configured LiDAR topics and compressed inputs of image bridges before playing. It gives up after 60 seconds, names the missing subscriptions, and starts playback anyway. Start both halves promptly if you launch them separately. [Bag player](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/lctk_launch/bag_play.py#L68)

## Topics, frames, and reliability

For `pcap_avi`, the playback for a LiDAR named `top` and a camera named `front` uses these topics.

```text
/sensing/lidar/top/pointcloud_raw
/sensing/lidar/top/velodyne_packets
/sensing/camera/front/image_raw
/sensing/camera/front/camera_info
```

Playback writes `top` and `front_optical_frame` into the sensor headers. For `bag` and `live`, inspect the running publishers' message headers for their frame labels. The session schema rejects device `frame_id` keys.

Transport Reliability is resolved per sensor subscription in this order.

| Order | Source |
|---|---|
| 1 | `qos:` on the sensor device |
| 2 | Top-level `qos:` in the manifest |
| 3 | Reliability offered for that topic in bag `metadata.yaml`, when available |
| 4 | `best_effort` |

The accepted values are `reliable` and `best_effort`. A RELIABLE subscriber cannot receive from a BEST_EFFORT publisher, so LCTK refuses a `reliable` setting for a topic whose bag metadata offers `best_effort`. LCTK's own detection and transform topics use fixed reliability settings.

## Run a session

```bash
just run ~/calib/my-rig
```

`just run` starts the data source and the calibration graph. It accepts a path or looks up a bare session name in `./sessions/` and the installed share. `just demo` runs `sample3-hollow-velodyne`. For direct launch, pass the session directory or its `session.yaml` as an explicit path.

```bash
ros2 launch lctk_launch session.launch.py \
    session:="$HOME/calib/my-rig"
```

An explicit mode such as `just solver_mode=manual run ~/calib/my-rig` or `solver_mode:=assisted` on the ROS launch command takes precedence over the manifest's `solver_mode:`. With neither setting, `just` defaults to `assisted` and direct ROS launch defaults to `continuous`.

### Run playback and calibration separately

`session.launch.py` starts both launch files below. The data-source half supplies the sensor topics, and the calibration half uses the manifest to build the Node Plan and wire its subscriptions. External publishers can supply the same topics when you start calibration separately.

```mermaid
flowchart TB
    Manifest["session.yaml"] --> Data
    Manifest --> Calibrate
    subgraph DataSource["Data-source launch"]
        Data["session_data.launch.py"] --> Playback["Playback and configured image bridges"]
    end
    subgraph Calibration["Calibration launch"]
        Calibrate["calibrate.launch.py"] --> Plan["Node Plan: nodes, parameters and remappings"]
        Plan --> Graph["Detectors and selected solver path"]
    end
    Playback --> Topics["ROS 2 sensor topics"]
    External["Live drivers or external playback"] --> Topics
    Topics --> Graph
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Data,Playback,External,Topics camera
    class Calibrate,Plan,Graph calibration
    class Manifest output
    style DataSource fill:none,stroke:#8593a5
    style Calibration fill:none,stroke:#a18f7e
```

Start these commands in separate sourced terminals when you want to control the two halves independently. For a live rig with everything already publishing, run only the calibration command.

```bash
# Data source and configured live or bag image bridges
ros2 launch lctk_launch session_data.launch.py session:="$HOME/calib/my-rig"
```

```bash
# Calibration graph
ros2 launch lctk_launch calibrate.launch.py config_file:="$HOME/calib/my-rig/session.yaml"
```

`just sample-data ~/calib/my-rig` and `just calibrate ~/calib/my-rig/session.yaml` run the same halves through `play_launch`. Calibration-only launch also accepts a plain calibration YAML. When it reads a session manifest, it validates the `data:` section. Playback and any configured `data.republish` bridges run from the data-source launch.

### RViz layout

`session.launch.py` chooses the explicitly supplied `rviz_config:=` first, then `rviz.rviz` in the session directory, then the shared `config/rviz/calibration.rviz`. Calibration-only launch uses its own default unless you pass `rviz_config:=` explicitly. A layout can refer to specific devices, topics, and frame labels. Set its Fixed Frame and displays for the running rig. [Layout selection](https://github.com/NEWSLabNTU/LCTK/blob/322a7d1/ros/lctk_launch/launch/session.launch.py#L56)

### Find an example

Run `just sessions` to see which recordings are present locally. Read the session's own README for rig notes, data requirements, and the level of verification.

| Example | Data and verification |
|---|---|
| `sample3-hollow-velodyne` | The pcap and AVI ship in git. `just demo` uses them to demonstrate both detectors and the LiDAR-camera transform on one Board Placement. |
| `sample1`, `sample2`, `sample4`, `sample5` | The recordings ship in git. The session READMEs record detection smoke results. They do not supply ground truth for an extrinsic. |
| `twolidar-vlp32-falcon`, `solid600-handheld-vlp`, `solid600-handheld-seyond`, `constellation-solid600-handheld` | These examples use bags supplied separately. Check each README and the manifest's `data.path`. |
| `seyond-left`, `seyond-right`, `multi-host-example` | Live session manifests. Start the actual sensors or an appropriate source before launching calibration. |

For a whole-rig run with ground truth and generated sensor data, use the simulation in [example projects](./projects.md#examples).

## Startup refusals

| What the check reports | What to inspect |
|---|---|
| Missing session path or missing `session.yaml` | Pass the session directory or manifest path. |
| Missing data path, `metadata.yaml`, `lidar.pcap`, or `video.avi` | Check the resolved `data.path` or `data.dir` and the files inside it. |
| Missing device topic for `live` or `bag`, or explicit topic for `pcap_avi` | Apply the [topic rules for that data source](#choose-a-data-source). |
| Device topic absent from bag metadata and republish outputs | Compare the configured name with the recorded topic or the bridge output. |
| Unresolvable substitution, unknown key, or device `frame_id` | Check the path syntax and [supported settings](./configuration.md). |
| Bag offers `best_effort` for a `reliable` subscription | Check both device and session `qos:` settings. |
| Timestamp failures during `lctk_session check` | Follow the per-topic stamp diagnostics and fix the clock or recording before calibrating. |

## Run outputs

For an assisted-capture archive, set `assisted.review_archive_path` to a path such as
`$(session-dir)/out/detections.json`. That setting defaults to an empty path; the
review page's archive action does not prompt for one. Keep the session manifest and
the exact target/detector files together with the resulting archive so the calibration
can be reviewed later.

For target, detector, and camera settings, see [Configuration](./configuration.md). For field capture and review, see the [Field Validation Runbook](./field-validation.md).
