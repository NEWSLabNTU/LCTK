#!/usr/bin/env bash
# Build the relocatable LCTK payload for this host's ROS distro and CPU.
#
# The payload is a `colcon build --merge-install` of the workspace: one prefix
# holding bin/, lib/ and share/, which the pip front end (dist/lctk) unpacks into
# $LCTK_HOME/<version>/<distro>-<arch> and runs with that prefix on
# AMENT_PREFIX_PATH and its lib/ on LD_LIBRARY_PATH. Nothing in it may depend on
# where it was built; setup/dist/check-relocation.sh verifies that.
#
# The build uses its own build and install bases (default tmp/dist/), never the
# development build/ and install/. colcon-cargo-ros2 also writes cargo configs
# into the source tree (.cargo/config.toml and ros/*/.cargo/config.toml) pointing
# at whichever build base ran last; they are saved before and restored after, so
# `just build` in the same checkout keeps working.
#
# Usage:
#   setup/dist/build-payload.sh [--version V] [--work DIR] [--out DIR]
#                               [--url-base URL] [--skip-build]
#
# Output, in --out (default <work>/out):
#   lctk-<version>-<distro>-<arch>.tar.xz   the payload (xz: Python's tarfile
#                                           reads it with no extra tool)
#   lctk-<version>-<distro>-<arch>.json     its manifest entry: url, size, sha256
#
# Environment: ROS_DISTRO selects /opt/ros/<distro>; else the only one present.
# PARALLEL_WORKERS (default 2) and CARGO_BUILD_JOBS reach colcon and cargo.
set -euo pipefail

# Everything runs inside main, so bash parses the whole script before it starts:
# editing this file during a long build cannot change what the running build does.
main() {
    local root
    root=$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)
    cd "$root"

    local version="" work="$root/tmp/dist" out="" url_base="" skip_build=0
    while [[ $# -gt 0 ]]; do
        case "$1" in
            --version) version="$2"; shift 2 ;;
            --work) work="$2"; shift 2 ;;
            --out) out="$2"; shift 2 ;;
            --url-base) url_base="$2"; shift 2 ;;
            --skip-build) skip_build=1; shift ;;
            -h|--help) sed -n '2,26p' "${BASH_SOURCE[0]}"; exit 0 ;;
            *) echo "build-payload: unknown argument '$1'" >&2; exit 2 ;;
        esac
    done

    # The front end's version is the payload's: `pip install lctk==X` downloads
    # payload X and refuses any other.
    if [[ -z "$version" ]]; then
        version=$(sed -n 's/^__version__ *= *"\(.*\)"/\1/p' dist/lctk/src/lctk/__init__.py)
    fi
    [[ -n "$version" ]] || {
        echo "build-payload: no version (dist/lctk/src/lctk/__init__.py)" >&2; exit 1; }

    local distro="${ROS_DISTRO:-}"
    if [[ -z "$distro" ]]; then
        local found
        mapfile -t found < <(find /opt/ros -mindepth 1 -maxdepth 1 -type d -printf '%f\n' 2>/dev/null | sort)
        if [[ ${#found[@]} -ne 1 ]]; then
            echo "build-payload: set ROS_DISTRO (found under /opt/ros: ${found[*]:-none})" >&2
            exit 1
        fi
        distro="${found[0]}"
    fi
    local arch
    arch=$(uname -m)
    case "$arch" in amd64) arch=x86_64 ;; arm64) arch=aarch64 ;; esac

    local name="lctk-$version-$distro-$arch"
    local build_base="$work/build" install_base="$work/install"
    out="${out:-$work/out}"
    local stage="$work/stage/$name"

    # setup.bash reads unset variables; -u would abort it.
    set +u
    # shellcheck disable=SC1090
    source "/opt/ros/$distro/setup.bash"
    set -u

    if [[ "$skip_build" -eq 0 ]]; then
        build "$work" "$build_base" "$install_base"
    fi

    [[ -d "$install_base/share/ament_index" ]] || {
        echo "build-payload: $install_base is not a built install space" >&2; exit 1; }

    echo "build-payload: staging $stage"
    rm -rf "$stage"
    mkdir -p "$(dirname "$stage")"
    # -L: a merged, copied install has no symlinks into the source tree, and any
    # that slipped in must become files or they would dangle after relocation.
    cp -rL "$install_base" "$stage"

    # Not runtime content: Python caches, colcon's bookkeeping, and the Rust
    # sources of the generated bindings (only a cargo build reads those).
    find "$stage" -name __pycache__ -type d -prune -exec rm -rf {} +
    rm -rf "$stage/share/colcon-core"
    find "$stage/share" -mindepth 2 -maxdepth 2 -type d -name rust -prune -exec rm -rf {} +

    local f
    # ament_cmake records the build's AMENT_PREFIX_PATH as each package's parent
    # prefixes. Keep only what exists on a user's host too (/opt/ros/<distro>).
    while IFS= read -r -d '' f; do
        local kept
        kept=$(tr ':' '\n' <"$f" \
            | grep -vxF -e "$install_base" -e "$(realpath -m "$install_base")" | paste -sd: || true)
        printf '%s' "$kept" >"$f"
    done < <(find "$stage/share/ament_index/resource_index/parent_prefix_path" -type f -print0 2>/dev/null)

    # Strip ELF executables and shared objects.
    while IFS= read -r -d '' f; do
        if [[ "$(head -c4 "$f" | od -An -tx1 | tr -d ' \n')" == "7f454c46" ]]; then
            strip --strip-unneeded "$f" 2>/dev/null || echo "build-payload: could not strip $f" >&2
        fi
    done < <(find "$stage" -type f \( -perm -u+x -o -name '*.so' -o -name '*.so.*' \) -print0)

    local commit
    commit=$(git rev-parse HEAD 2>/dev/null || echo unknown)
    python3 - "$stage/payload.json" "$version" "$distro" "$arch" "$commit" <<'PY'
import json, sys, datetime
path, version, distro, arch, commit = sys.argv[1:]
meta = {
    "format": 1,
    "name": "lctk",
    "version": version,
    "distro": distro,
    "arch": arch,
    "commit": commit,
    "built": datetime.datetime.now(datetime.timezone.utc).strftime("%Y-%m-%dT%H:%M:%SZ"),
    # The payload's own `lctk`, which the front end runs for every command it
    # does not answer itself.
    "entrypoint": "lib/lctk_project/lctk",
}
with open(path, "w") as f:
    json.dump(meta, f, indent=2)
    f.write("\n")
PY

    mkdir -p "$out"
    local archive="$out/$name.tar.xz"
    tar -C "$stage" --sort=name --owner=0 --group=0 --numeric-owner -cf - . \
        | xz -T0 -6 > "$archive"

    local size sha base url
    size=$(stat -c %s "$archive")
    sha=$(sha256sum "$archive" | cut -d' ' -f1)
    base=$(basename "$archive")
    url="${url_base:+${url_base%/}/}$base"
    python3 - "$out/$name.json" "$version" "$distro" "$arch" "$url" "$size" "$sha" <<'PY'
import json, sys
path, version, distro, arch, url, size, sha = sys.argv[1:]
entry = {"version": version, "distro": distro, "arch": arch,
         "url": url, "size": int(size), "sha256": sha}
with open(path, "w") as f:
    json.dump(entry, f, indent=2)
    f.write("\n")
PY
    echo "build-payload: $archive ($size bytes, sha256 $sha)"
}

# colcon build into the dist build/install bases: the same package set and order
# as `just build`, merged, copied (no --symlink-install) and in release.
build() {
    local work="$1" build_base="$2" install_base="$3"
    local backup="$work/cargo-config-backup"
    mkdir -p "$work"
    rm -rf "$backup"
    mkdir -p "$backup"

    # Save the cargo configs colcon-cargo-ros2 rewrites in the source tree and put
    # them back however this script exits.
    local f configs
    mapfile -t configs < <(find .cargo ros/*/.cargo -maxdepth 1 -name config.toml 2>/dev/null)
    for f in "${configs[@]}"; do
        mkdir -p "$backup/$(dirname "$f")"
        cp -p "$f" "$backup/$f"
    done
    # shellcheck disable=SC2064
    trap "restore_cargo_configs '$backup'" EXIT

    local workers="${PARALLEL_WORKERS:-2}"
    colcon build \
        --base-paths ros \
        --build-base "$build_base" \
        --install-base "$install_base" \
        --merge-install \
        --parallel-workers "$workers" \
        --packages-ignore conflux conflux_cpp \
        --cmake-args -DCMAKE_BUILD_TYPE=Release \
        --cargo-args --profile=release
    # conflux_cpp builds its FFI crate through CMake, which links the library from
    # the crate's own target/ directory; pin it there as `just build` does (the
    # root cargo config's target-dir would move it).
    CARGO_TARGET_DIR="$PWD/ros/conflux/conflux_cpp/rust/target" colcon build \
        --base-paths ros \
        --build-base "$build_base" \
        --install-base "$install_base" \
        --merge-install \
        --packages-select conflux_cpp \
        --cmake-args -DCMAKE_BUILD_TYPE=Release
}

restore_cargo_configs() {
    local backup="$1" f
    find .cargo ros/*/.cargo -maxdepth 1 -name config.toml -delete 2>/dev/null || true
    while IFS= read -r -d '' f; do
        f="${f#./}"
        mkdir -p "$(dirname "$f")"
        cp -p "$backup/$f" "$f"
    done < <(cd "$backup" && find . -name config.toml -print0)
}

main "$@"
