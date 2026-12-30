# Projects: Calibrating from Your Own Directory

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

## The files

```
my-rig/
  lctk.yaml            # the one file you write                         [commit]
  lctk.lock            # what lctk resolved: topics, frames, fingerprints [commit]
  runs/<time>/         # one directory per run, and runs/latest          [ignored]
  .lctk/local.yaml     # settings of this host                           [ignored]
  .lctk/cache/         # discovery results and live takes               [ignored]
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
  `falcon_k`, `robin_w`) picks its detector preset for the target; `detector:` names a tuning
  file instead. A camera may set `max_rate_hz`.
- **Topics are discovered.** A sensor is matched to a topic by message type and, where several
  topics share a type, by its name appearing in the topic or in the messages' `frame_id`.
  Where that cannot decide, `lctk plan` says so; state the topic once, as `topic:` on the
  sensor or as `topics: {cam0: /other/image}` on one recording.
- **`targets`** are ids from the catalog (`lctk init` lists them) or files in `targets/`.
- **`recordings`**: `bag:` a rosbag2 directory, or `live: auto` for a running stack.
  `data://walk1` resolves against the data root in `.lctk/local.yaml`, so recordings stay
  out of git and the project moves between hosts unchanged.
- **`calibrate`** chooses the recordings to solve and the reference sensor, and may set
  `ptp`, `solve_period_s`, `min_observations` and `final_after_idle_s`.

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
| `lctk version` | which LCTK is running, and from where |

`lctk` finds the project from the current directory or any parent, as git does;
`--project <dir>` names one explicitly.

## Runs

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

## Live rigs

With your stack running, `lctk run live` discovers the sensor topics in the graph, starts
the calibration graph, and records what it sees into a **take**,
`.lctk/cache/takes/live@<time>/`. Move the board; the review page is at
`http://127.0.0.1:8090`. Press Ctrl+C to finish: the final solve runs then.

Every take is kept and locked. Solve one again with `lctk run live@latest` or
`lctk run live@<time>`, alone or with other recordings in `calibrate.recordings`.

## Sessions

Projects replace [sessions](./sessions.md), which still work through `just` inside the
repository while the migration completes.
