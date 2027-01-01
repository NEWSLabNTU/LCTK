# Calibration sessions

A session describes one calibration run. Use the [Calibration Sessions guide](../book/src/user-guide/sessions.md) for the manifest, supported sources, runtime frame labels, launch arguments, and checks.

## What is in a session directory

- `session.yaml` describes the data source, devices, Calibration Targets, and synchronization.
- `README.md` describes the recording or rig and any limits on its verification.
- `data/` may hold shipped recordings. Larger bags are supplied separately at the manifest's path.
- `bbox.json5`, `camera_info.yaml`, and `rviz.rviz` are optional run-specific assets.
- `out/` is for run outputs and is excluded from the installed session.

Use `$(session-dir)` for files beside the manifest. Shared presets use `$(find-pkg-share lctk_launch)`.

## The shipped sessions

Run `just sessions` to see which recordings are present. The [example guide](../book/src/user-guide/sessions.md#find-an-example) distinguishes demo playback, detection smoke coverage, and live or external data. Read the README for the session you select.

## Running a session

From the repository root, `just run <name-or-path>` starts the whole session. A direct ROS launch takes an explicit path to a directory or its `session.yaml`.

```bash
ros2 launch lctk_launch session.launch.py session:=/abs/path/to/session
```

See the book's [split playback and calibration commands](../book/src/user-guide/sessions.md#run-playback-and-calibration-separately) if sensors or a bridge should be launched separately.

## Inspecting and creating sessions

```bash
just sessions
just new ~/calib/my-rig seyond-left
just check ~/calib/my-rig
```

The scaffold excludes the template's recording and run outputs. Edit the source, topics, and detector settings for your rig before validating. LCTK reads frame labels from sensor message headers when the graph runs.
