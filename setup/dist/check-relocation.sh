#!/usr/bin/env bash
# Check that a payload archive runs from wherever it is unpacked.
#
# Installs the archive through the pip front end (dist/lctk, run from source)
# into a scratch LCTK_HOME, hides the build's own install base while it runs,
# and from a bare environment (no ROS sourced, no workspace sourced) runs:
#
#   - every ELF in the payload through ldd: no "not found";
#   - a Python console script (lctk_session list) and the conflux_py FFI load;
#   - a Rust node (aruco_generator_node --help);
#   - an interface lookup through the ament index (ros2 interface show);
#   - a launch file's resolution (ros2 launch ... --show-args);
#
# and fails on any text file that still names the build or source tree, other
# than colcon's POSIX-sh setup scripts and CMake exports (see below).
#
# Usage: setup/dist/check-relocation.sh [ARCHIVE] [--work DIR]
#   ARCHIVE defaults to the newest tmp/dist/out/lctk-*.tar.xz.
set -euo pipefail
# SC2016: the single-quoted snippets run in the payload environment, expanded there.
# shellcheck disable=SC2016,SC2012,SC2001

main() {
    local root
    root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
    cd "$root"

    local archive="" work="$root/tmp/dist"
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --work) work="$2"; shift 2 ;;
            -h|--help) sed -n '2,18p' "${BASH_SOURCE[0]}"; exit 0 ;;
            *) archive="$1"; shift ;;
        esac
    done
    if [[ -z "$archive" ]]; then
        archive=$(ls -t "$work"/out/lctk-*.tar.xz 2>/dev/null | head -n1 || true)
    fi
    [[ -f "$archive" ]] || { echo "check-relocation: no payload archive (run just payload)" >&2; exit 1; }

    # The distro is the archive's own; the front end checks it again on install.
    local distro
    distro=$(basename "$archive" | sed -E 's/^lctk-.+-([a-z]+)-[a-z0-9_]+\.tar\.xz$/\1/')

    local scratch="$work/relocated"
    rm -rf "$scratch"
    mkdir -p "$scratch"

    # Hide the install base the payload was copied from, so a path that still
    # points into it fails here instead of quietly working.
    local hidden=""
    if [[ -d "$work/install" ]]; then
        hidden="$work/install.hidden-by-check"
        mv "$work/install" "$hidden"
        # shellcheck disable=SC2064
        trap "mv '$hidden' '$work/install'" EXIT
    fi

    # A bare environment: what a user has after `pip install lctk` in a new shell.
    local -a bare=(env -i "HOME=$HOME" "PATH=/usr/local/bin:/usr/bin:/bin"
        "PYTHONPATH=$root/dist/lctk/src" "LCTK_HOME=$scratch/home" "LCTK_NO_DOWNLOAD=1"
        "LCTK_ROS_DISTRO=$distro" "ROS_LOG_DIR=$scratch/ros-log" "TERM=dumb")
    local -a lctk=("${bare[@]}" python3 -m lctk)

    echo "== install $archive into $scratch/home"
    "${lctk[@]}" install --from "$archive"
    "${lctk[@]}" version

    local fails=0
    check() {
        local what="$1"; shift
        local log="$scratch/check.log"
        if "$@" >"$log" 2>&1; then
            echo "ok   $what"
        else
            echo "FAIL $what"
            sed 's/^/     /' "$log" | tail -n 20
            fails=$((fails + 1))
        fi
    }

    local prefix
    prefix=$("${lctk[@]}" exec sh -c 'echo "$LCTK_PAYLOAD"')

    check "every ELF resolves its libraries" "${lctk[@]}" exec bash -c '
        bad=0
        while IFS= read -r -d "" f; do
            if [[ "$(head -c4 "$f" | od -An -tx1 | tr -d " \n")" == "7f454c46" ]]; then
                missing=$(ldd "$f" 2>/dev/null | grep "not found" || true)
                if [[ -n "$missing" ]]; then echo "$f:"; echo "$missing"; bad=1; fi
            fi
        done < <(find "$LCTK_PAYLOAD" -type f \( -perm -u+x -o -name "*.so" -o -name "*.so.*" \) -print0)
        exit $bad'
    check "python console script: lctk_session list" \
        "${lctk[@]}" exec ros2 run lctk_launch lctk_session list
    check "conflux_py loads libconflux_ffi.so from the payload" \
        "${lctk[@]}" exec python3 -c '
import os, conflux_py._ffi as f
assert f._lib is not None, "libconflux_ffi.so not found"
assert f._lib_path.startswith(os.environ["LCTK_PAYLOAD"]), f._lib_path
print(f._lib_path)'
    check "rust node: aruco_generator_node --help" \
        "${lctk[@]}" exec ros2 run aruco_generator_node aruco_generator_node --help
    check "interface lookup: lctk_interfaces/msg/BoardObservation" \
        "${lctk[@]}" exec ros2 interface show lctk_interfaces/msg/BoardObservation
    check "launch file: calibrate.launch.py --show-args" \
        "${lctk[@]}" exec ros2 launch lctk_launch calibrate.launch.py --show-args
    check "rust typesupport: python imports lctk_interfaces" \
        "${lctk[@]}" exec python3 -c 'from lctk_interfaces.msg import BoardObservation; BoardObservation()'

    # Text files that still name the build or source tree. colcon's POSIX-sh setup
    # scripts (setup.sh, local_setup.sh, share/<pkg>/package.sh) must hard-code
    # their prefix, because sh cannot find its own location; the .bash/.zsh ones
    # and the front end do not need them. CMake export files are for building
    # against the payload, not running it. Anything else is a failure.
    echo "== text files naming the build or source tree"
    local -a pats=(-e "$work/install" -e "$work/build" -e "$root/ros/" -e "$root/rust/")
    grep -rIl "${pats[@]}" "$prefix" 2>/dev/null >"$scratch/abs-paths.txt" || true
    local known unknown
    known=$(grep -cE '(/setup\.sh|/local_setup\.sh|/package\.sh|\.cmake)$' "$scratch/abs-paths.txt" || true)
    unknown=$(grep -vE '(/setup\.sh|/local_setup\.sh|/package\.sh|\.cmake)$' "$scratch/abs-paths.txt" || true)
    echo "     $known colcon sh setup scripts / CMake exports (expected; see $scratch/abs-paths.txt)"
    if [[ -n "$unknown" ]]; then
        echo "FAIL other files name the build or source tree:"
        sed 's/^/     /' <<<"$unknown"
        fails=$((fails + 1))
    else
        echo "ok   no other file names the build or source tree"
    fi

    if [[ "$fails" -gt 0 ]]; then
        echo "check-relocation: $fails check(s) failed" >&2
        exit 1
    fi
    echo "check-relocation: all checks passed"
}

main "$@"
