# Testing

Use the repository recipes so tests run with the ROS 2 and Cargo configuration the
workspace expects. Run commands from the repository root unless noted otherwise.

## Build before testing

After [setting up the development environment](./build-system.md), build the workspace
and source its installed packages:

```bash
just build
source install/setup.bash
```

## Run the test suites

```bash
just test
```

This runs Rust workspace tests with Cargo Nextest and the Python test suites registered in the root `justfile`. The Python suites cover launch and sessions, synchronization, pairwise and joint calibration, projects and pipelines, quality, target loading, export, setup, and the distribution front end. The recipe also checks that Cargo Nextest can collect Rust test targets.

Rust tests live in each crate's `tests/` directory and inline `#[cfg(test)]` modules.
Python tests live under the relevant ROS package's `test/` directory. The repository
uses `just test` as the complete entry point rather than running `cargo test` or
`colcon test` against an assumed package layout.

## Exercise playback and example projects

Run the integration check that matches the behavior you are changing.

| Command | What it checks |
|---|---|
| `just smoke` | Launches available shipped sessions selected by the smoke suite and checks that detector topics emit real detections. This verifies data flow through the ROS graph. |
| `just test-examples` | Runs the rendered example project through `lctk` and checks sensor poses and clock offsets against its ground truth. Recorded examples run when their data is available through `LCTK_DATA_ROOT`. |

Both commands use the built workspace and take longer than the package tests. See [example projects](../user-guide/projects.md#examples) for the available runs.

## Lint and documentation checks

```bash
just lint-rust  # nightly rustfmt check and clippy
just lint-py    # ruff checks and Python formatting check
just lint       # both Rust and Python lint checks
```

For documentation changes, build the mdBook from `book/`:

```bash
cd book
just build
```

`just check-docs` checks relative Markdown links in `docs/`, `book/src/`, and selected
repository README/CONTRIBUTING files. It strips anchors without validating that their
headings exist, so it is not a substitute for building the book.

## When a test or recipe changes

Keep each test reachable through the documented recipe, and verify that a deliberately
failing assertion makes that recipe exit non-zero before trusting newly wired test
coverage. The repository's root `AGENTS.md` records known pitfalls in the build and
test entry points.
