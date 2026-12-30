# LCTK Projects: Declarative Calibration Outside the Checkout

Status: accepted design. Tracking issues (label `T-projects`): Phase 1
[#165](https://github.com/NEWSLabNTU/LCTK/issues/165), Phase 2
[#166](https://github.com/NEWSLabNTU/LCTK/issues/166), Phase 3
[#167](https://github.com/NEWSLabNTU/LCTK/issues/167), Phase 4
[#168](https://github.com/NEWSLabNTU/LCTK/issues/168), Phase 5
[#169](https://github.com/NEWSLabNTU/LCTK/issues/169).

## Goal

A user should be able to calibrate a rig without the LCTK source tree, from a directory of
their own, by writing one file that states what the rig is, where its data comes from and
where results should go, and by running one command.

LCTK should serve three kinds of user with the same files:

- a **beginner** who arrives with raw files (a LiDAR `.pcap`, a camera `.mp4`) and no ROS
  sensor pipeline;
- a user who arrives with **rosbags** recorded from their own stack;
- an **integrator** whose stack (Autoware, say) is running, who wants to calibrate live or
  record and calibrate, and who wants the result written back into the stack's own files.

Each of them should also be able to come back months later, recalibrate the same rig, and
see what moved.

## What is wrong today

An end-to-end audit (Refs #155 to #164) and a test from outside the checkout found:

- LCTK runs only from inside its repository. `just` runs every recipe from the repository
  directory, so a session path relative to the user's own directory does not resolve, and
  every recipe sources the repository's `install/setup.bash`. `play_log/` is written into the
  repository.
- `lctk_session list` looks only in `./sessions` and the installed share directory.
- A session's `session.yaml` mixes four things that change at different rates: the sensors
  (fixed for a rig), the target, the data source (one per recording) and solve settings.
  Twenty shipped sessions are mostly copies of each other that differ in one of these.
- Host-specific values (recording paths, review port, bind host) sit in the committed
  manifest next to the rig description.
- Results (`out/`) are written into the directory the user commits.
- Raw files are supported only as `pcap_avi`: one Velodyne pcap and one AVI with fixed file
  names. Every other format means writing a ROS sensor pipeline first.
- The command sequence is long: `new`, edit, `check`, `run`, then `export_joint` with
  frame-mapping arguments the user must remember.

## Prior art

| | ships as | user's directory | notes |
|---|---|---|---|
| scensim | `pip install` front end; per-distro prebuilt colcon tarball from GitHub Releases | a "testbench" ROS package, all committed; host-made files under a log root from an environment variable | refuses a ROS distro mismatch, naming the fix; examples ship with expected output |
| play_launch | `pip install` front end; per (distro, CPU) payload checked by size, sha256 and its own manifest | working directory by default, explicit paths win; each run directory is self-describing with a `latest` link | "which binary am I running" must be easy to answer |
| DVC | `dvc.yaml` written by hand, `dvc.lock` written by the tool | | `dvc repro` reruns only stale stages; `--dry` shows them |
| Kalibr | | bag + target YAML in, `camchain` YAML + PDF report out | |
| direct_visual_lidar_calibration | | `preprocess` turns a bag into a dataset directory, then `calibrate` | |
| robot_calibration | | a capture phase, then a calibrate phase | |

## Names

| concept | name | why |
|---|---|---|
| the user's directory | **project**, manifest `lctk.yaml` | a manifest named after the tool, as `dvc.yaml` and `Cargo.toml` |
| resolved, machine-written state | **`lctk.lock`** | as `dvc.lock`: the user edits the manifest, the tool writes the lock |
| the physical set of sensors | **rig** (`rig:`) | "camera rig" in the multi-camera literature; Autoware's "sensor kit" stays in the Autoware format |
| the board | **target** (`targets:`) | Kalibr's target YAML; already LCTK's Calibration Target |
| recorded or live data | **recording** (`recordings:`) | plain, and fits a bag, a raw-file pipeline and a live stack alike |
| files to topics | **pipeline** | a ROS launch file, which is what it is |
| one execution | **run** (`runs/<time>/`) | |
| the result of a run | **solution** (`solution.json`) and `report.md` | unchanged |
| the link placing the rig in a vehicle tree | **anchor** (`anchor:`) | |
| commands | **`lctk run`**, **`lctk plan`** | `dvc repro`, Terraform `plan`; calibration is a job that ends, not a service brought `up` |

Rejected: **capture** (already a Capture in the domain language: one retained Detection
Pair), **session** (read as a Claude session; it also meant rig plus data plus settings at
once), **workspace** (a colcon workspace), **dataset** and **sequence** (a published
collection, KITTI-style naming).

## Project layout

```
my-rig/
  lctk.yaml              # the one file the user writes                          [commit]
  lctk.lock              # resolved topics, frames, pipelines, file hashes         [commit]
  targets/               # custom target definitions; otherwise the catalog        [commit]
  intrinsics/<cam>.yaml  # camera_info for cameras whose data carries none          [commit]
  pipelines/             # the user's own pipelines, if any                         [commit]
  exports/               # files that export: writes inside the project           [commit if wanted]
  runs/<time>/           # one directory per run, plus runs/latest                  [ignored]
  .lctk/local.yaml       # host settings: data root, ports, bind host, ROS domain   [ignored]
  .lctk/cache/           # pipeline output bags, discovery results                  [ignored]
  .gitignore             # written by lctk init
```

Every fact is stated in one place:

| fact | lives in |
|---|---|
| sensors: name, type, model, intrinsics, detector override | `rig:` |
| board geometry | a target file, referred to by id |
| each data source | `recordings:` |
| what to solve over and with which settings | `calibrate:` |
| where the rig sits in a vehicle tree | `anchor:` |
| where results go | `export:` |
| topics, frame ids, pipeline versions, file hashes | `lctk.lock`, written by the tool |
| paths and ports of this host | `.lctk/local.yaml` or environment variables, never `lctk.yaml` |

`data://<path>` in `lctk.yaml` resolves against the data root in `.lctk/local.yaml`
(`LCTK_DATA_ROOT` overrides it), so recordings stay out of git and the project moves between
hosts unchanged.

## `lctk.yaml`

```yaml
rig:
  top_lidar:   { type: lidar,  model: vlp32c }
  front_lidar: { type: lidar,  model: falcon_k }
  cam0:        { type: camera }

targets: [solid_600_aruco_1_v1]

recordings:
  walk1:   { bag: data://walk1 }
  walk2:
    pipeline: lctk_pipelines/velodyne_pcap
    args: { pcap: data://walk2/lidar.pcap, model: VLP32C }
  live:    { live: auto }

calibrate:
  recordings: [walk1, walk2]
  reference: top_lidar

anchor: { sensor: top_lidar, parent: base_link, from: autoware }

export:
  autoware:
    sensor_kit: ~/autoware/.../sensor_kit_calibration.yaml
    frames: { top_lidar: velodyne_top_base_link, cam0: camera0/camera_link }
  tf:   { file: exports/static_tf.launch.py }
  urdf: { file: exports/sensors.urdf.xacro }
```

Rules:

- **Topics are discovered, and stated only when discovery cannot decide.** A sensor's topic
  is matched by message type and the `frame_id` in its headers; a recording may add
  `topics: { cam0: /other/image }` where it differs, or a sensor `topic:` that holds for
  every recording. What discovery decided is written to
  `lctk.lock`, so it is visible and reviewed in a diff.
- **Detector tuning comes from the target and the sensor's `model`.** A sensor may name a
  `detector:` file to override it.
- **Every section refuses a key nothing reads**, as the session manifest does today
  (ADR-0006).
- Solve settings that today live in `constellation:` (`solve_period_s`, `min_observations`,
  `final_after_idle_s`) move under `calibrate:`. `review_port` and `review_bind_host` are
  host settings and move to `.lctk/local.yaml`.

## `lctk.lock`

Written by `lctk run` and `lctk plan`, committed. It changes when inputs or exports change,
never merely because a run happened:

- **Per recording:** each sensor's topic, message type and frame id; the pipeline, its version
  and the sha256 of every input file; the cache key of the recorded bag. A changed input file,
  pipeline version or discovered topic shows up as a lock diff, and `lctk run` treats that
  recording as stale.
- **Per export:** the sha256 of each file an `export:` entry wrote and the run it came from, so
  a committed export can be traced to its run.

A run's own provenance (LCTK version, payload, command, recordings, solve options) lives in
`runs/<time>/run_info.json`, not in the lock: runs are ignored by git, and recording every
run in a committed file would make the lock change on every run.

## Commands

```
lctk run [recording...]   # bring everything up to date: preprocess, check, calibrate, export
lctk plan                 # what run would do, and every gap, without doing anything
lctk init [dir] [--from-bag B | --from-live | --example NAME]   # write a draft lctk.yaml
lctk review [run]         # summarise a finished run (reopening its review page: later)
lctk version              # LCTK version, payload, ROS distro, where each is installed
```

`lctk run` with no arguments goes through these steps and skips any whose result is up to date:

1. **Resolve.** Discover topics and frames, fill in `lctk.lock`.
2. **Preprocess.** Start each `pipeline:` recording whose cache entry is missing and record its
   output into `.lctk/cache/pipelines/<key>/`.
3. **Check.** What `lctk_session check` does today: paths, topics, types, stamps, intrinsics,
   targets, whether the targets can be told apart.
4. **Calibrate.** Run the Constellation solve over `calibrate.recordings` when they, or
   `calibrate:`, changed since the last run; otherwise reuse the last run. The review page is
   up during the solve. A `live` recording is recorded into the cache while it is solved, as
   one take per run named `<recording>@<time>` and locked like any bag. Takes are never
   overwritten; `calibrate.recordings` may name `live@latest` or a specific take to solve one
   again.
5. **Export.** For each `export:` entry, show the difference against what is there now, then
   write it, preserving comments and keeping a `.bak`.

`lctk plan` prints the same steps with "needed" or "up to date", the difference per sensor
against the current calibration in sigmas, and every gap (a camera with no intrinsics, a
sensor no recording covers, an mp4 whose start time is a guess) before anything runs.

`lctk init` is optional and only writes a draft `lctk.yaml`; the file stays the single source.
`--from-bag` and `--from-live` list the topics, recognise point clouds, packets, images,
compressed images and camera_info, and draft one sensor per frame id.

`just` stays as the developer interface inside the repository.

## Pipelines: raw files as example ROS pipelines

LCTK's core reads only ROS topics. A raw format becomes topics through a **pipeline**: a ROS
launch file that reads files and publishes sensor messages, plus a descriptor next to it:

```yaml
# lctk_pipelines/pipelines/velodyne_pcap.yaml
launch: velodyne_pcap.launch.py
args:
  pcap:   { required: true, kind: file }          # file | dir | value
  model:  { required: true, choices: [VLP16, VLP32C, VLS128] }
  sensor: { default: lidar }
publishes:
  - { type: sensor_msgs/msg/PointCloud2, sensor_type: lidar }
time: guessed             # absolute | container | guessed
depends: [velodyne_driver, velodyne_pointcloud]
exclude: [".*/velodyne_packets"]
```

As implemented (#167), a descriptor may also carry `time_note` (words `lctk plan` adds to its
time warning), `quiet_s` and `start_timeout_s` (when preprocessing stops or gives up), and a
`depends` entry may be `{package, install}` for a driver that is not in the ROS apt
repositories. The Velodyne driver stamps packets as it reads them from the file, so a pcap's
time is `guessed`, not `absolute`; only `image_folder`, whose file names carry the stamps,
ships as `absolute`.

- **Contract.** The pipeline publishes messages with real header stamps and frame ids and
  exits when its input ends. The descriptor states what it publishes and how good its time
  source is. Nothing else about the format reaches the core.
- **Drivers.** A descriptor lists the packages its launch file needs
  (`depends: [velodyne_driver]`). Nothing is installed implicitly: `lctk plan` names a missing
  package and the command to install it. `lctk_pipelines` itself depends on none of them.
- **Discovery.** Descriptors are found in the project's `pipelines/` and, through the ament
  index, in any ROS package that registers them. One mechanism serves LCTK's own pipelines,
  the user's and third parties'.
- **Cache.** The recorded output is keyed by the pipeline's version, its arguments and the
  sha256 of its input files. Nothing is preprocessed twice. As implemented: the version is
  the content of the descriptor, its launch file and any file beside them that the launch
  file names; a file argument enters the key by content, not path, so moving the data keeps
  the cache; files are hashed once and remembered by (path, size, mtime) in
  `.lctk/cache/hashes.json`.
- **Preprocessing** starts the launch file as its own process group and records every topic
  it publishes (less graph bookkeeping, diagnostics, image_transport plugin topics and the
  descriptor's `exclude`) with `ros2 bag record` into mcap, on a private ROS domain so
  nothing else on the host leaks in. It stops when the launch exits or the recording stops
  growing for `quiet_s` (drivers rarely exit at the end of a file), checks that every
  published type was recorded, and moves the bag into the cache in one rename. A recording
  is played at its own pace, so playback is not bit-reproducible: the cache freezes one
  playing.
- **Shipped pipelines** live in an `lctk_pipelines` package and double as templates: Velodyne
  pcap (via `velodyne_driver`), Seyond pcap, video files, image folders with timestamps, and
  today's `pcap_avi` rewritten as one. (Seyond ships as an untested template: no Seyond pcap
  was available when it was written.) A user with an unsupported sensor copies the nearest one
  and changes the driver node, so the list of formats grows outside LCTK.
- **One idea, three sources.** A `live` recording is a pipeline the user already runs; a `bag`
  is a pipeline already recorded; `pipeline:` is one LCTK starts from files.
- **Limit.** A file with no reliable time source (most mp4 files) gets a coarse start time.
  The solve's clock-offset estimate corrects it only within the board's motion, and
  `lctk plan` says so.

## Formats: export and import

`solution.json` is the single source of truth for a result: every sensor's pose in the
reference sensor's frame with covariance, clock offsets and intrinsics. A **format** turns it
into another stack's files and, where it can, reads that stack's current calibration back.

The core handles three concerns once, for every format:

1. **Anchor.** A solution is relative to its reference sensor; a stack wants a vehicle tree.
   The top-level `anchor:` names one sensor and its parent frame, and where that link's value
   comes from: `from: autoware | urdf | tf | value`. A rig has one tree, so there is one anchor.
2. **Frame names.** The rig's frame ids come from message headers via `lctk.lock`. A format
   maps them to its own names only where they differ.
3. **Conventions.** Optical versus REP-103 body camera frames, transform direction, RPY versus
   quaternion. Each format declares what it uses; the conversions are written and tested once.
   `lctk_autoware_export` keeps owning Autoware's.

Reading matters as much as writing. The current calibration, read in the user's format, is
the starting guess for the solve, the reference `lctk plan` compares against, and what is
scored when checking a calibration without solving. For an Autoware user the file they already
have is both input and output.

| format | reads | writes |
|---|---|---|
| `autoware` | `sensor_kit_calibration.yaml` | same file, patched |
| `tf` | the live `/tf_static` tree, or a launch file or YAML | static TF launch file or YAML; or publishes |
| `urdf` | a URDF or xacro | a xacro snippet of fixed joints |
| `kalibr`, `mrcal`, JSON | | later |

Further formats register through Python entry points (`lctk.formats`) (not yet built).

A result whose verdict is "not usable" is not exported unless `lctk run --export-anyway`
says so: writing it into a stack's calibration would do harm that is easy to miss.

The current calibration as the solve's starting guess is not built: Constellation's
initialisation is good enough unaided on every recording so far, and seeding it would need
the solver to accept prior poses.

**TF on a live stack.** A run publishes to `/tf_static` only when `export.tf.publish: true`.
Otherwise the solver's `/tf_static` is remapped to `/lctk/tf_static`
(`constellation.tf_topic` in the generated session), which the review page and RViz show, so it never
competes with a stack's own sensor-kit TF.

## Distribution

Following scensim and play_launch:

- `pip install lctk` installs a small pure-Python front end. On first use it fetches the
  payload for this host's ROS distro and CPU: a relocatable `colcon --merge-install` build of
  LCTK, from GitHub Releases, checked by size, sha256 and its own manifest before it is
  unpacked into `$LCTK_HOME/<version>/<distro>-<arch>`. `install --from <archive>` works
  offline.
- The user sources their own `/opt/ros/<distro>`. A distro mismatch is refused, naming the fix.
- The front end puts the payload's `lib/` and prefix on `LD_LIBRARY_PATH` and
  `AMENT_PREFIX_PATH` for every child process, because interfaces are found through the ament
  index, not an RPATH.
- Stable releases are `v*` tags; nightlies are pre-releases. Several payload versions can
  coexist. `lctk version` answers which one is running.
- A source build stays possible and is used the same way.
- colcon-cargo-ros2 must be tested under `--merge-install` early; it broke there for scensim.

## Migration

- Sessions become projects. Each shipped session becomes a `recordings:` entry of the project
  for its rig; the near-duplicates collapse into a few example projects shipped with the
  install, each with a README stating what a good run prints.
- `session.yaml`, `lctk_session` and `$(session-dir)` are retired once projects cover them. A
  retired key or command is refused with the name of its replacement, not aliased.
- `out/` and `out/.../previous/` give way to `runs/<time>/` and `runs/latest`.
- `export_joint` becomes the `autoware` format.

## Out of scope

- The pairwise solvers. `lctk` runs Constellation only; assisted, manual and continuous modes
  stay reachable through `just` until Phase 3 of the Constellation track retires them.
- Intrinsic calibration. Phase 1 requires CameraInfo in the recording; a camera without it
  gets its intrinsics from a pipeline (phase 3), which may publish CameraInfo from a file in
  `intrinsics/`. Estimating intrinsics from the board is a later addition.
- A `.deb` channel and Docker images.

## Phases

1. **Projects and the `lctk` command, in the source tree.** `lctk.yaml`, `lctk.lock`,
   `.lctk/local.yaml`, `data://`, `runs/`; `run`, `plan`, `init`, `review`, `version`;
   bag and live recordings; discovery. Works from any directory.
2. **Formats and anchor.** `autoware`, `tf` and `urdf`, reading and writing; comparison in
   `plan`; the `/lctk/` TF policy on live stacks.
3. **Pipelines.** The descriptor contract, discovery, the cache, `lctk_pipelines` with
   Velodyne, Seyond, video and image folders.
4. **Examples and migration.** Example projects with expected output, used as acceptance
   tests; retire sessions.
5. **Distribution.** Payload builds and the front end, release workflow, `--merge-install`.

## Decisions

- `lctk.lock` records recordings and exports, not runs.
- A live recording is kept as one take per run, `<recording>@<time>`.
- Pipelines declare their driver packages; LCTK installs none of them.
- Pipeline descriptors sit next to their launch files, found in the project's `pipelines/` and
  through the ament index.
- The first formats are `autoware`, `tf` and `urdf`, each reading and writing; Kalibr, mrcal
  and JSON writers come later.
- `anchor:` is one top-level section shared by every format.
