# Projects: Calibrating from Your Own Directory

Use a project to describe a rig and its recordings once, check the resolved inputs, and run a joint calibration. For direct control of one ROS launch or a pairwise solver, use a [session](./sessions.md).

A **project** is a directory of your own, anywhere, that describes one rig. You write one
file, `lctk.yaml`; the `lctk` command does the rest. Nothing in it depends on where LCTK is
installed or checked out.

Design: `docs/design/specs/2026-12-30-lctk-projects-design.md`.

## Quick start

```bash
source /opt/ros/humble/setup.bash
source <lctk>/install/setup.bash        # a source build; puts `lctk` on PATH

mkdir my-rig && cd my-rig
lctk init --from-bag ~/data/walk1        # draft lctk.yaml from what the bag holds
lctk plan                                # what lctk makes of it, and every gap
lctk run                                 # calibrate; results in runs/latest/
```

## Examples

```bash
lctk examples                                  # list them
lctk init --example handheld-solid600 my-rig   # copy one; its README says what it needs
```

| example | what it shows |
|---|---|
| `simulation` | a rendered rig with ground truth: no hardware or data needed |
| `sample-velodyne-camera` | the shipped pcap and video, turned into a recording by a pipeline |
| `handheld-solid600` | three sensors from two recorded walks, solved together |
| `golf-cart` | a live rig calibrated beside its own stack, exported to Autoware |
| `multi-host` | a live rig whose sensors sit on several hosts |

Each example's README shows what a good run prints. `just test-examples` runs the
simulation against its ground truth, and every recorded example whose data
`LCTK_DATA_ROOT` points at.

## The files

```
my-rig/
  lctk.yaml            # the one file you write                         [commit]
  lctk.lock            # what lctk resolved: topics, frames, fingerprints [commit]
  runs/<time>/         # one directory per run, and runs/latest          [ignored]
  .lctk/local.yaml     # settings of this host                           [ignored]
  pipelines/           # your own pipelines, if any                    [commit]
  intrinsics/<cam>.yaml # camera_info for cameras whose files carry none [commit]
  .lctk/cache/         # discovery results, live takes, pipeline output [ignored]
  .gitignore           # written by lctk init
```

### `lctk.yaml`

```yaml
rig:
  top_lidar:   { type: lidar,  model: vlp32c }
  front_lidar: { type: lidar,  model: falcon_k }
  cam0:        { type: camera }

targets: [solid_600_aruco_1_v1]

recordings:
  walk1: { bag: data://walk1 }
  live:  { live: auto }

calibrate:
  recordings: [walk1]      # default: every bag recording
  reference: top_lidar
```

- **`rig`** lists the sensors. A lidar's `model` (`vlp32c`, `vlp16`, `vls128`, `os1_128`,
  `falcon_k`, `robin_w`) picks its detector preset for the target; `detector:` names another
  preset of that target (`velodyne_bbox`) or a tuning file, and `bbox:` a crop box for a
  tuning in bbox mode. A camera may set `max_rate_hz`.
- **Topics are discovered.** A sensor is matched to a topic by message type and, where several
  topics share a type, by its name appearing in the topic or in the messages' `frame_id`.
  Where that cannot decide, `lctk plan` says so; state the topic once, as `topic:` on the
  sensor or as `topics: {cam0: /other/image}` on one recording.
- **`targets`** are ids from the catalog (`lctk init` lists them) or files in `targets/`.
- **`recordings`**: `bag:` a rosbag2 directory, `live: auto` for a running stack, or
  `pipeline:` raw files turned into topics (see [Pipelines](#pipelines-raw-files)).
  `data://walk1` resolves against the data root in `.lctk/local.yaml`, so recordings stay
  out of git and the project moves between hosts unchanged.
- **`calibrate`** chooses the recordings to solve and the reference sensor, and may set `ptp`, `solve_period_s`, `min_observations`, `final_after_idle_s` and `playback_rate`. Bag recordings play at `1.0` by default. Set `playback_rate: 0.5` to play them at half speed when detectors cannot keep up. The accepted range is greater than zero up to `10.0`. This also applies to cached bags produced by raw-file pipelines. The [Constellation report](./constellation.md#outputs) estimates frame loss when enough observations are available.

Every section refuses a key it does not read, naming what it accepts.

### `.lctk/local.yaml`

What differs between machines: `data_root`, `review_port` (8090), `review_bind_host`
(127.0.0.1), `rviz` (false) and `ros_domain_id`. `LCTK_DATA_ROOT`, `LCTK_REVIEW_PORT` and
`LCTK_REVIEW_BIND_HOST` override them.

### `lctk.lock`

Written by `lctk plan` and `lctk run`; commit it. For each recording it records the topic,
type and frame each sensor resolved to and a fingerprint of the data, so a moved topic or a
replaced recording shows up as a diff. It never records runs.

## Commands

| command | does |
|---|---|
| `lctk run [recording...]` | resolves, checks and calibrates; reuses the last run when nothing changed (`--force` runs anyway) |
| `lctk plan [recording...]` | the same resolution and checks, without running; lists every gap |
| `lctk init [dir] [--from-bag B \| --from-live] [--target T]` | writes a draft `lctk.yaml` |
| `lctk review [run]` | summarises a finished run |
| `lctk pipelines` | lists the pipelines a project can name, with their arguments |
| `lctk version` | which LCTK is running, and from where |

`lctk` finds the project from the current directory or any parent, as git does;
`--project <dir>` names one explicitly.

## Runs

`lctk plan` discovers topics and checks the inputs without starting calibration. Read its gaps before running. A topic match or missing dependency may need your attention. `lctk run` repeats the resolution and, when a new run is needed, generates a session manifest for each selected recording. If a raw-file pipeline needs preprocessing, it first records the published topics into a cached bag and resolves that recording again. Planning reports needed preprocessing without starting it.

```mermaid
flowchart TB
    subgraph Inputs["Project inputs"]
        Project["lctk.yaml and host settings"]
        Bag["ROS bag or live topics"]
        Raw["Raw-file pipeline"] -->|"Preprocess on run if needed"| Cache["Cached ROS bag"]
    end
    subgraph Planning["Resolve and plan"]
        Resolve["Resolve recordings, topics and frames"] --> Lock["lctk.lock"]
        Resolve -->|"New run"| Sessions["Generate a session per recording"]
    end
    Project --> Resolve
    Bag --> Resolve
    Cache --> Resolve
    Sessions --> SessionRun["Run and solve each session"]
    SessionRun -->|One recording| Results["Report and rig transforms in runs/latest/"]
    SessionRun -->|Several recordings| Joint["Combine observations and solve"]
    Joint --> Results
    classDef lidar fill:#1d604a,stroke:#37866f,color:#fff
    classDef camera fill:#264e87,stroke:#5079b0,color:#fff
    classDef calibration fill:#874e16,stroke:#af783d,color:#fff
    classDef output fill:#4b5058,stroke:#747c88,color:#fff
    class Project,Bag,Raw,Cache camera
    class Resolve,Sessions,SessionRun,Joint calibration
    class Lock,Results output
    style Inputs fill:none,stroke:#8593a5
    style Planning fill:none,stroke:#a18f7e
```

The lock records each resolved recording's inputs. [Raw-file preprocessing](#pipelines-raw-files)

Each run gets `runs/<time>/`, and `runs/latest` points at the newest:

- `report.md`, `solution.json`, `transforms.yaml`, `static_transforms.launch.py`,
  `sensors.urdf.xacro.snippet` and `observations.jsonl`, as described in
  [Constellation](./constellation.md#outputs);
- `run_info.json`: the LCTK version, the command, the recordings with their lock entries,
  and whether the run finished;
- `recordings/<name>/`: each recording's generated `session.yaml`, its own outputs and its
  logs (`log/console.log` holds every node's output).

With one recording, its final result is the run's result. With several, each recording
runs through the graph in turn and their observations are then solved together.

A bag recording ends by itself: the run stops once the final solve is written, about ten
seconds after playback ends. A run is reused when the rig, targets, `calibrate` section,
recordings and LCTK version are all unchanged.

## Anchor and exports

A solution places every sensor relative to its reference sensor. To write it into
another stack, tell lctk where that sensor sits in the vehicle (`anchor:`, one for the
rig) and where results go (`export:`):

```yaml
anchor: { sensor: top_lidar, from: autoware }

export:
  autoware:
    sensor_kit: ~/autoware/.../sensor_kit_calibration.yaml
    frames: { top_lidar: velodyne_top_base_link, front_lidar: front_lidar_base_link,
              cam0: camera0/camera_link }
  tf:   { file: exports/static_tf.launch.py }   # or .yaml; publish: true, see below
  urdf: { file: exports/sensors.urdf.xacro }
```

- **`anchor.from`** says where the anchor sensor's pose already lives:
  - `autoware`: its entry in `export.autoware.sensor_kit` (the parent is the kit frame,
    `sensor_kit_base_link` unless `kit_frame:` says otherwise). That entry is the measured
    reference and is never rewritten;
  - `urdf`: the fixed joint whose child is the sensor's frame, in `anchor.file`;
  - `tf`: a transforms YAML in `anchor.file`, or, without a file, the live TF tree from
    `anchor.parent` to the sensor's frame;
  - `value`: `parent:` plus `value: {xyz: [x, y, z], rpy: [r, p, y]}` (metres, radians).
  
  `link:` names the sensor in the source when it differs from its header frame. Without an
  anchor, the reference sensor's frame is the parent.
- **Frames.** `tf` and `urdf` name each sensor by the `frame_id` its messages carry, as
  recorded in `lctk.lock`; `frames:` maps a sensor to another name. The Autoware format
  writes cameras as `camera_link` (REP-103), converting from the optical frame the camera
  publishes; the other formats keep the optical frame.
- **`lctk plan`** shows, per export, what would change, per sensor in degrees, millimetres
  and sigmas of the solution's own uncertainty, before anything is written.
- **`lctk run`** writes every export after calibrating (or reusing an unchanged run). A file
  lctk replaces is kept once as `<file>.bak`; the Autoware file keeps its comments.
  `lctk.lock` records each written file's sha256 and the run it came from.
- **A "not usable" result is not exported.** `lctk run --export-anyway` overrides that.

### TF while calibrating

The solver publishes the tree it solves while it runs. On a live stack that publishes
its own sensor-kit TF, the two would compete, so lctk publishes it on `/lctk/tf_static`
instead. Set `export.tf.publish: true` to publish on `/tf_static`.

## Live rigs

With your stack running, `lctk run live` discovers the sensor topics in the graph, starts
the calibration graph, and records what it sees into a **take**,
`.lctk/cache/takes/live@<time>/`. Move the board; the review page is at
`http://127.0.0.1:8090`. Press Ctrl+C to finish: the final solve runs then.

Every take is kept and locked. Solve one again with `lctk run live@latest` or
`lctk run live@<time>`, alone or with other recordings in `calibrate.recordings`.

## Pipelines: raw files

LCTK reads only ROS topics. A raw file (a pcap, a video, a folder of images) becomes topics
through a **pipeline**: a ROS launch file that reads files and publishes sensor messages,
with a descriptor next to it that says what the launch file takes and what it publishes.
A pipeline recording names one and gives its arguments:

```yaml
recordings:
  sample3:
    pipeline: lctk_pipelines/pcap_avi
    args:
      pcap: data://sample3/lidar.pcap
      video: data://sample3/video.avi
      camera_info: intrinsics/front_center.yaml
      lidar: top              # name topics and frames after the rig's sensors
      camera: front_center
```

`lctk run` **preprocesses** it first: it starts the launch file, records everything it
publishes with `ros2 bag record` into `.lctk/cache/pipelines/<key>/`, and stops when the
launch exits or its output has been quiet for a few seconds (most drivers keep running
after their file ends). From then on the recording is a bag like any other, locked in
`lctk.lock` with `source: pipeline`, the pipeline, its version, the arguments as written
and the sha256 of every input file.

Nothing is preprocessed twice. The cache key covers the pipeline (its descriptor and
launch file, by content), its arguments and the content of its input files, so moving the
data to another data root keeps the cache, while editing a file or the pipeline does not.
Input files are hashed once and remembered by size and modification time.

Preprocessing runs on a private ROS domain, so nothing else on the host leaks into the
recording. It plays files at their recorded pace: a ten-second capture takes ten seconds.

### Shipped pipelines

`lctk pipelines` lists them with their arguments. They live in the `lctk_pipelines`
package, which itself depends on none of their drivers:

| pipeline | reads | needs | time |
|---|---|---|---|
| `lctk_pipelines/velodyne_pcap` | a Velodyne pcap (`model`: VLP16, VLP32C, VLS128) | `velodyne_driver`, `velodyne_pointcloud` | guessed |
| `lctk_pipelines/video` | a video file plus a camera_info YAML | `gscam` | guessed |
| `lctk_pipelines/pcap_avi` | both of the above, started together | all three | guessed |
| `lctk_pipelines/image_folder` | images named by their stamps (`1700000000.25.png` or nanoseconds) | `lctk_pipelines` | absolute |
| `lctk_pipelines/seyond_pcap` | a Seyond/Innovusion pcap; **untested**, a template | Seyond's `innovusion` driver | guessed |

Each publishes `/sensing/lidar/<sensor>/pointcloud_raw` with frame `<sensor>`, or
`/sensing/camera/<sensor>/image_raw` and `camera_info` with frame `<sensor>_optical_frame`.
Give the `sensor` (or `lidar`/`camera`) argument the rig's sensor name and discovery needs
no help.

`lctk plan` reports a missing driver package and how to install it
(`sudo apt install ros-humble-velodyne-driver`); LCTK installs nothing itself.

The camera pipelines (`video`, `pcap_avi`, `image_folder`) take an optional `fps`: at most
that many frames per second of video, the rest dropped evenly before anything is recorded.
Left out, every frame is kept, which is what the solve wants: each camera frame is a board
observation of its own and helps pin the camera's clock offset. Reach for `fps` only when
a host cannot keep up with the full frame rate, and try `calibrate.playback_rate` first,
which slows playback without losing frames. Changing `fps` changes the cache key, so the
recording is preprocessed again.

```yaml
recordings:
  walk1:
    pipeline: lctk_pipelines/video
    args: { video: data://walk1.mp4, camera_info: intrinsics/cam0.yaml, sensor: cam0, fps: 10 }
```

### Time

A descriptor states how good its stamps are, and `lctk plan` warns about anything but
`absolute`:

- **`absolute`**: the stamps come from the sensor's own clock, or were recorded with the
  data (image folders).
- **`container`**: the file's recorded start time plus each frame's offset; as good as
  the clock of the device that wrote the file.
- **`guessed`**: stamped when played. Timing within the file is kept, and sensors played by
  one pipeline (`pcap_avi`) share that clock, but alignment with anything played
  separately is a guess. The solve's clock-offset estimate corrects an offset only within
  the board's motion.

### Writing your own

Copy the nearest shipped pipeline into the project's `pipelines/` and change it:

```bash
lctk pipelines                      # shows where each descriptor is installed
cp <share>/lctk_pipelines/pipelines/velodyne_pcap.{yaml,launch.py} pipelines/
mv pipelines/velodyne_pcap.yaml pipelines/my_lidar.yaml   # and the launch file, if you like
```

then name it without a package, `pipeline: my_lidar`. A bare name is looked up in the
project's `pipelines/`; `<package>/<name>` in `share/<package>/pipelines/` of any installed
package, so a ROS package can ship pipelines the same way `lctk_pipelines` does.

A descriptor:

```yaml
description: what it reads and what it publishes
launch: my_lidar.launch.py    # next to this file
args:
  pcap:   { required: true, kind: file }          # file | dir | value | number
  fps:    { kind: number }                        # a number above zero; optional, no default
  model:  { required: true, choices: [A, B] }
  sensor: { default: lidar }
publishes:
  - { type: sensor_msgs/msg/PointCloud2, sensor_type: lidar }   # lidar | camera | camera_info
time: guessed                 # absolute | container | guessed
time_note: optional words lctk plan adds to the time warning
depends: [my_driver]          # or {package: my_driver, install: how to get it}
exclude: [".*/packets"]       # topics not to record (optional)
quiet_s: 5                    # stop once output is quiet this long (optional)
start_timeout_s: 60           # fail when nothing arrives this long (optional)
```

The contract: the launch file declares exactly these arguments (`file` and `dir` ones
arrive as absolute paths), publishes messages with real header stamps and frame ids, and
plays its input once. `file` and `dir` arguments may be `data://` paths or relative to the
project.

## Projects and sessions

Use a project for a joint Constellation solve with topic discovery, run records, and configured exports. For each recording, `lctk` generates a session manifest and runs it through `session.launch.py` in Constellation mode.

Write a [session manifest](./sessions.md) directly when you want to control the ROS launch or run a pairwise workflow such as manual or assisted LiDAR-camera capture. A hand-authored session can also select `solver_mode: constellation`.

`lctk plan --live --stamps` listens to every live sensor topic and flags stamps in the
future, large latency or drift before you calibrate.
