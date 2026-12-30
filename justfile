# LCTK Build System
#
# This justfile provides build and launch commands for LCTK.

set shell := ["bash", "-uc"]

# Keep just's generated recipe scripts inside the repository. Some hosts expose
# XDG_RUNTIME_DIR as read-only, which otherwise prevents any recipe from starting.
set tempdir := "tmp"

# Default configuration values
debug_mode := "true"
log_level := "info"
rviz_enabled := "true"
# Empty: the session's own `solver_mode:` decides, else default_solver_mode.
solver_mode := ""
default_solver_mode := "assisted"
enable_overlay := "true"
enable_judge := "true"

# The settings every launching recipe forwards, composed once so `run` and
# `calibrate` cannot drift in what they pass.
#
# A variable, deliberately, not a shared recipe: a recipe would have to be
# invoked as a nested `just`, which starts a fresh process with the DEFAULT
# variable values, so `just debug_mode=false run <session>` would silently
# forward `debug_mode:=true`. Variables are substituted in this invocation.
_forwarded := "debug_mode:=" + debug_mode + \
    " log_level:=" + log_level + \
    " enable_rviz:=" + rviz_enabled + \
    (if solver_mode != "" { " solver_mode:=" + solver_mode } else { "" }) + \
    " default_solver_mode:=" + default_solver_mode + \
    " enable_overlay:=" + enable_overlay + \
    " enable_judge:=" + enable_judge

# Show available commands
default:
    @just --list

# Build all ROS packages using colcon and cargo-ros2
# The conflux packages LCTK depends on (conflux_cpp + conflux_py) are built
# first by `build-conflux`; the rest of ros/conflux (conflux, conflux-ros2)
# is excluded because it uses a git rclrs that conflicts with our crates.io rclrs.
# Build all ROS packages (colcon + cargo-ros2)
build: _check-python-env
    #!/usr/bin/env bash
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    # M-18: the workspace root needs a [patch.crates-io] block or cargo re-resolves the
    # wildcard ROS message crates and dies on the yanked sensor_msgs. colcon-cargo-ros2
    # >= 0.5.3 writes that block into the root .cargo/config.toml itself, in which case
    # this is a no-op; on older versions it synthesises the root config from the
    # per-package ones. On a never-yet-built tree there is nothing to read either way --
    # that is fine, colcon is about to create it and the post-build call picks it up.
    ./setup/scripts/sync-root-cargo-config.sh || \
        echo "no per-package cargo config yet; root config will be synthesised after colcon"
    # L-16 guard: colcon-cargo-ros2 generates Rust bindings once, then marks itself done
    # with build/.colcon/bindgen.lock and never re-checks its outputs. After a partial
    # clean (rm -rf build/<pkg>) the lock survives, generation is skipped, and every
    # Rust package fails with "failed to read .../rosidl_cargo/.../Cargo.toml".
    # Compare persistent source manifests, not mtimes, so additions, edits and
    # deletions all invalidate the cached generated wrapper.  The helper accepts
    # only build/<pkg>/rosidl_cargo/<same-pkg> as a deletion target.
    ./setup/scripts/guard-rosidl-bindings.sh --check

    # L-29 guard: --symlink-install symlinks package data files into build/ and install/
    # instead of copying them. When a source file is later deleted -- a launch file dropped
    # in a rebase, say -- the symlink is left behind pointing at nothing, and the next build
    # fails with "can't copy '<path>': doesn't exist or not a regular file". The path it
    # names still shows up in `ls`, because a dangling symlink is a directory entry without
    # a target, so the message reads as nonsense until you know to look for that.
    #
    # A broken symlink is never useful: colcon recreates the ones that should exist. Prune
    # them before building rather than making the developer decode the error.
    for tree in build install; do
        if [[ -d "$tree" ]]; then
            pruned=$(find "$tree" -xtype l -print -delete 2>/dev/null | wc -l)
            if [[ "$pruned" -gt 0 ]]; then
                echo "removed $pruned dangling symlink(s) under $tree/ (L-29)"
            fi
        fi
    done

    colcon build \
        --base-paths ros \
        --packages-ignore conflux conflux_cpp \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo \
        --cargo-args --profile=test-release
    # conflux_cpp builds its Rust FFI crate through CMake and links
    # rust/target/release/libconflux_ffi.so. colcon-cargo-ros2 writes a workspace-wide
    # `target-dir` into the root .cargo/config.toml, which that nested crate inherits
    # from the second build on, so its library lands elsewhere and the link fails.
    # Build it on its own with its target directory pinned back where CMake looks,
    # after the main build: the root config's patches name binding crates that only
    # exist once the main build has generated them.
    CARGO_TARGET_DIR="$PWD/ros/conflux/conflux_cpp/rust/target" colcon build \
        --base-paths ros \
        --packages-select conflux_cpp \
        --symlink-install \
        --cmake-args -DCMAKE_BUILD_TYPE=RelWithDebInfo
    # Refresh from what colcon just wrote. Never hand-maintain this file: a *stale*
    # root config fails the build with "Unable to update .../install/.../rust"
    # (AGENTS.md Known Issue 1).
    ./setup/scripts/sync-root-cargo-config.sh
    ./setup/scripts/guard-rosidl-bindings.sh --record

# Build the conflux packages LCTK needs at runtime.
# conflux_cpp builds the libconflux_ffi.so that conflux_py loads via ctypes; the
# solver nodes import conflux_py and fail to start without it. Only these two
# packages are selected so the git-rclrs conflux/conflux-ros2 packages are skipped.
# Guard: this project runs against the SYSTEM python that ROS 2 Humble and apt's OpenCV were
# built against. A pip `--user` install lands in ~/.local/lib/python3.10/site-packages, which
# precedes /usr/lib/python3/dist-packages on sys.path and silently shadows the apt package.
# Three of these have already bitten, and all fail far from the cause:
#
#   setuptools >= 80  removed the `setup.py develop --editable` step colcon uses for
#                     --symlink-install  ->  "error: option --editable not recognized",
#                     which kills every ament_python package at BUILD time.
#   numpy >= 2        breaks the ABI apt's cv2 was compiled against  ->  "ImportError:
#                     numpy.core.multiarray failed to import", which kills every solver
#                     node at RUN time, after a clean build.
#   scipy >= 1.15     requires numpy >= 1.23 (apt has 1.21)  ->  "TypeError:
#                     'numpy._DTypeMeta' object is not subscriptable" inside scipy at
#                     TEST/RUN time, wherever scipy.optimize is imported.
#
# Never `pip3 install --user` setuptools, numpy, or scipy on this machine.
_check-python-env:
    @bash setup/scripts/check-python-env.sh

# Set up the development environment
setup *args:
    ./setup.sh {{ args }}

# Clean all build artifacts
clean:
    rm -rf build install log target

# Format code (Rust + Python)
format:
    cargo +nightly fmt
    ruff format ros/

# Everything. Minutes, because clippy is minutes -- reach for lint-py or
# lint-rust while iterating and run this before pushing.
# Run every lint (Rust + Python)
lint: lint-rust lint-py

# Rust only. This is the slow half: clippy over all targets takes minutes.
# rustfmt is pinned to nightly, so stable `cargo fmt` produces a diff this
# rejects -- see the nightly note in AGENTS.md.
# Lint Rust (nightly rustfmt + clippy)
lint-rust:
    cargo +nightly fmt --check
    cargo clippy --all-targets --

# Fast: seconds, not minutes. What to run while iterating on Python.
# Lint Python (ruff check + format)
lint-py:
    ruff check ros/ dist/
    ruff format --check ros/ dist/

# Check that every relative link in the docs resolves.
# Part of the release gate: a link that rots after a file moves or is deleted
# is only caught if something checks it.
# Verify every relative link under docs/ resolves
check-docs:
    python3 setup/scripts/check-doc-links.py

# Audit Rust dependencies for RUSTSEC advisories (Phase 4).
# Must run in the sourced build env: a bare `cargo audit` re-resolves the wildcard ROS
# message crates against crates.io and hits the yanked sensor_msgs. Tracked exceptions
# live in .cargo/audit.toml with justification.
# Check dependencies for RUSTSEC advisories
audit:
    #!/usr/bin/env bash
    set -eo pipefail
    source /opt/ros/humble/setup.bash
    source install/setup.bash
    cargo audit

# Guard (M-18): prove the Rust suite can be COLLECTED before running it.
#
# The failure this exists to catch is silent. When the workspace root has no
# .cargo/config.toml, cargo re-resolves the wildcard ROS message crates against
# crates.io and aborts on the yanked sensor_msgs 4.2.3 -- it never compiles a
# single test. That is easy to mistake for an environment hiccup and work around
# by cd'ing into a package dir, which is exactly how the lidar_board_detector
# tests stayed broken and unnoticed from commit 2a4fd49 until 2026-08-11.
# `cargo nextest list` compiles every test target without running any, so a
# non-zero test count is proof the suite is real before `just test` reports on it.
_check-rust-tests-collectable:
    #!/usr/bin/env bash
    set -eo pipefail

    if ! ./setup/scripts/sync-root-cargo-config.sh; then
        echo "" >&2
        echo "=====================================================================" >&2
        echo " RUST TESTS COULD NOT BE COLLECTED: no root .cargo/config.toml" >&2
        echo "=====================================================================" >&2
        echo " The root config could not be synthesised (see the error above)." >&2
        echo " Nothing was tested. Run 'just build' first." >&2
        exit 1
    fi

    # Keep stderr OUT of $listing: cargo writes "Compiling ..."/"Finished" there, and
    # counting those would make an empty suite look populated.
    errlog=$(mktemp)
    trap 'rm -f "$errlog"' EXIT
    if ! listing=$(cargo nextest list --workspace --cargo-profile test-release 2>"$errlog"); then
        cat "$errlog" >&2
        echo "" >&2
        echo "=====================================================================" >&2
        echo " RUST TESTS COULD NOT BE COLLECTED: 'cargo nextest list' failed" >&2
        echo "=====================================================================" >&2
        echo " The test targets did not compile, so NO Rust test ran and none can." >&2
        echo " This is NOT a passing suite -- see the compiler/cargo error above." >&2
        echo "" >&2
        echo " If it is 'sensor_msgs = \"*\" ... is yanked', the root" >&2
        echo " .cargo/config.toml is missing or stale (M-18). Fix with: just build" >&2
        exit 1
    fi

    count=$(grep -c '[^[:space:]]' <<<"$listing" || true)
    if [[ "${count:-0}" -eq 0 ]]; then
        echo "" >&2
        echo "=====================================================================" >&2
        echo " RUST TESTS COULD NOT BE COLLECTED: zero tests found" >&2
        echo "=====================================================================" >&2
        echo " 'cargo nextest list --workspace' succeeded but listed no tests." >&2
        echo " An empty suite passes vacuously; refusing to report that as green." >&2
        exit 1
    fi
    echo "rust test collection OK: $count tests"

# Run all tests (Rust + Python)
test: _check-rust-tests-collectable
    #!/usr/bin/env bash
    set -eo pipefail
    ./setup/scripts/test-guard-rosidl-bindings.sh

    cargo nextest run --workspace --cargo-profile test-release --no-fail-fast
    source install/setup.bash
    mkdir -p tmp/ros-log
    export ROS_LOG_DIR="$PWD/tmp/ros-log"
    export RCUTILS_LOGGING_DIRECTORY="$ROS_LOG_DIR"
    # `python3 -m pytest`, not `pytest`: apt's python3-pytest installs the module and a
    # `pytest-3` script but no bare `pytest` on PATH, so the plain name exits 127 and the
    # Python half never runs. Same failure class as M-18 -- a suite that silently is not
    # reached. Must be the system python3 (see _check-python-env).
    # The validator is an optional local reference/student package, absent from main.
    validation_tests=()
    if [[ -d ros/lctk_extrinsic_validation/test ]]; then
        validation_tests+=(ros/lctk_extrinsic_validation/test/)
    fi
    # --rootdir: dist/lctk/pyproject.toml would otherwise become pytest's rootdir
    # for the whole run (pytest 6.2 picks the args' nearest pyproject.toml).
    python3 -m pytest --rootdir "$PWD" setup/test/ ros/lctk_target/test/ ros/lctk_launch/test/ ros/lctk_sync/test/ ros/lidar_to_camera_solver/test/ ros/lidar_to_lidar_solver/test/ ros/lctk_quality/test/ ros/lctk_constellation/test/ ros/lctk_project/test/ ros/lctk_pipelines/test/ ros/lctk_autoware_export/test/ ros/calibration_judge/test/ dist/lctk/tests/ "${validation_tests[@]}" -v --no-header

# Acceptance: run the example projects end to end (ros/lctk_examples). The
# simulation always runs and is checked against its ground truth; an example with
# recordings runs only when LCTK_DATA_ROOT points at them. Minutes per example.
test-examples *NAMES:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    OMP_NUM_THREADS="${OMP_NUM_THREADS:-8}" nice -n 10 python3 ros/lctk_examples/scripts/run_examples.py \
        --examples ros/lctk_examples/examples {{ NAMES }}

# Build the relocatable release payload for this host's ROS distro and CPU into
# tmp/dist/out/: lctk-<version>-<distro>-<arch>.tar.xz plus its manifest entry.
# A separate --merge-install build under tmp/dist/; build/ and install/ are not
# touched. Slow (a full release build). Extra arguments reach the script, e.g.
# `just payload --skip-build` to repack the last build.
payload *ARGS:
    nice -n 10 env CARGO_BUILD_JOBS="${CARGO_BUILD_JOBS:-8}" \
        setup/dist/build-payload.sh {{ ARGS }}

# Check that the last payload build runs from somewhere else: unpacks it into a
# scratch directory and runs a Python node, a Rust node, an interface lookup and
# a launch file resolution through the front end's environment.
check-payload *ARGS:
    setup/dist/check-relocation.sh {{ ARGS }}

# Build the pip front end's wheel into tmp/dist/wheel/ (in a venv under tmp/, so
# nothing is pip-installed into the system or user site).
wheel:
    #!/usr/bin/env bash
    set -eo pipefail
    python3 -m venv tmp/dist/venv
    tmp/dist/venv/bin/pip install -q --upgrade pip build
    tmp/dist/venv/bin/python -m build --wheel --outdir tmp/dist/wheel dist/lctk

# Launch a session's data playback only: just sample-data [<path-or-name>]
#
# Goes through session_data.launch.py rather than lctk_sample_data's launch file
# directly. The recordings now live inside their sessions, so the manifest is
# where the pcap, the avi, the topics and the frame ids come from -- driving the
# playback launch file directly would mean restating them here.
# Play a session's data only: just sample-data [<path-or-name>]
sample-data SESSION='sample3-hollow-velodyne':
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    # Resolve first, into a variable: under `set -e` a failing command substitution
    # aborts an assignment but NOT an argument, so inlining it would swallow the
    # "no session" message and launch against an empty path.
    session_path=$(just _session-path {{ SESSION }})
    play_launch launch \
        lctk_launch session_data.launch.py \
        session:="$session_path"

# Play every shipped recording and assert detections actually flow. Slow (~1 min
# per session) and deliberately NOT part of `just test`: it is the only check that
# would have caught M-29, where every unit gate passed while the pipeline was dead.
# Smoke-test the shipped sessions end to end
smoke:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    python3 -m pytest ros/lctk_launch/smoke/ -v --no-header

# List available sessions
sessions:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 run lctk_launch lctk_session list

# Validate a session without launching it: just check <path-or-name>
check SESSION:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    # Resolve first, into a variable: under `set -e` a failing command substitution
    # aborts an assignment but NOT an argument, so inlining it would swallow the
    # "no session" message and run the tool against an empty path instead.
    session_path=$(just _session-path {{ SESSION }})
    ros2 run lctk_launch lctk_session check "$session_path"

# Scaffold a new session: just new <new-path> [<template-path-or-name>]
new TARGET FROM='sample3-hollow-velodyne':
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    template_path=$(just _session-path {{ FROM }})
    ros2 run lctk_launch lctk_session new {{ TARGET }} --from "$template_path"

# Run a session end to end: just run <path-or-name>
run SESSION:
    #!/usr/bin/env bash
    set -eo pipefail
    # Resolve first, into a variable: under `set -e` a failing command substitution
    # aborts an assignment but NOT an argument, so inlining it would swallow the
    # "no session" message and launch against an empty path.
    session_path=$(just _session-path {{ SESSION }})
    source install/setup.bash
    play_launch launch \
        --web-addr 0.0.0.0:8000 \
        lctk_launch session.launch.py \
        session:="$session_path" \
        {{ _forwarded }}

# Run the shipped sample-data session end to end
demo: (run "sample3-hollow-velodyne")

# Resolve a session name to a path. Name lookup lives HERE, in the alias layer --
# the ros2 interface takes an explicit path and makes no assumption about where
# sessions live or where the user is standing.
_session-path SESSION:
    #!/usr/bin/env bash
    set -eo pipefail
    if [[ -e "{{ SESSION }}" ]]; then
        realpath "{{ SESSION }}"
    elif [[ -e "sessions/{{ SESSION }}" ]]; then
        realpath "sessions/{{ SESSION }}"
    else
        source install/setup.bash
        SHARE=$(ros2 pkg prefix lctk_launch --share)
        if [[ -e "$SHARE/sessions/{{ SESSION }}" ]]; then
            echo "$SHARE/sessions/{{ SESSION }}"
        else
            echo "no session '{{ SESSION }}' as a path, in ./sessions/, or in $SHARE/sessions/" >&2
            exit 1
        fi
    fi

# `just run` already opens RViz with the session's layout. This is for looking
# at a graph someone else started.
# Open RViz alone, with the default calibration layout
rviz:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    SHARE=$(ros2 pkg prefix lctk_launch --share)
    ros2 run rviz2 rviz2 -d "$SHARE/config/rviz/calibration.rviz"

# The calibration graph WITHOUT a data source -- for a rig whose sensors are
# already publishing, or a recording you are playing yourself. `just run` starts
# both halves and takes a session name; this takes an explicit path to a config
# and starts nothing else. It is also the only way to run a plain calibration
# config, which has no `data:` section for `run` to act on.
# Run the calibration graph alone, against a config file: just calibrate <path>
calibrate config_file:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    play_launch launch \
        --web-addr 0.0.0.0:8000 \
        lctk_launch calibrate.launch.py \
        config_file:="{{ config_file }}" \
        {{ _forwarded }}

# Launch interactive manual solver controller
extrinsic-solver-controller:
    #!/usr/bin/env bash
    set -eo pipefail
    source install/setup.bash
    ros2 run interactive_solver_controller interactive_solver_controller
