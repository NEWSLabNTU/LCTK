# Contributing

The repository's root `AGENTS.md` is the canonical development guide. It records the
current build and test workflow, coding conventions, issue-tracking rules, and known
environment pitfalls. Read it before making a change; use this page as a short
contribution checklist.

## Choose and scope the work

- Check [GitHub issues](https://github.com/NEWSLabNTU/LCTK/issues) before taking
  work. Assign yourself; do not take an issue assigned to someone else.
- Work on a `fix/...`, `feat/...`, or `docs/...` branch.
- Follow the project's domain vocabulary in `AGENTS.md`. In particular, keep a
  Target Definition distinct from Detector Tuning, and a numerical solve distinct
  from its Quality Verdict.
- Keep changes at the layer that owns the behavior. See
  [Architecture](./architecture.md) for package responsibilities.

## Build, test, and lint

Use the repository entry points from the project root:

```bash
just build
just test
just lint
```

For Python-only edits, also run `just lint-py`. For focused iteration, `just lint-rust`
and `just lint-py` run the language-specific checks. See [Build System](./build-system.md)
and [Testing](./testing.md) for their scope. Do not substitute raw `colcon build` or
`cargo test` for the workspace recipes.

For book changes, build the mdBook separately:

```bash
cd book
just build
```

Before reporting completion, state which relevant checks passed and which could not be
run.

## Coding conventions

- Use named Rust format arguments, such as `println!("{error}")`.
- Prefer direct struct initialization when constructing a value.
- Clone `Arc` values in the local scope before moving them into closures.
- Avoid broad Python exception handlers that hide errors.
- Keep tests attached to the code they exercise and include them in the repository's
  test entry point.

The root `AGENTS.md` has more detailed examples and project-specific rules.

## Investigate a calibration change

- Reproduce one case with a named session and a known recording. Enable `debug_mode` and use [the detector stages](./target-detection.md#background-and-diagnostics) to find the first result that differs. Record the session, observed frame labels, and the relevant node log with the change.
- For launch changes, inspect the configured topics with `just check`, then review the Node Plan tests before replaying the graph. For geometry changes, start with the shared Rust and Python geometry fixtures described in [Testing](./testing.md#run-a-focused-check).
- For runtime regressions, use the installed executable from the `test-release` build so a debugger or profiler can resolve symbols. Capture the failing command or node PID and the playback workload with the results. When comparing timings, use the same recording, preset, solver mode, and debug settings.

When reviewing a change, check ownership, units, and transform direction where data crosses package boundaries. For user-facing changes, include a reproducible command, the result you observed, and the relevant verification limits in the change summary. Use [Troubleshooting](../user-guide/troubleshooting.md#collect-evidence-for-a-report) for the evidence to include.

## Issues, documentation, and generated files

File each finding as a GitHub issue with `A-`/`C-`/`P-` labels. Multi-step work gets a
`C-tracking` issue with sub-issues. Close issues from the fixing commit with `Closes #N`.
`just check-docs` checks relative Markdown links in
`docs/`, `book/src/`, and selected repository README/CONTRIBUTING files; it does not
validate heading anchors.

Do not commit build-generated `Cargo.lock` changes as dependency updates. Follow the
separate dependency-update procedure documented in `docs/dependency-updates.md` and the root
`AGENTS.md`. The `ros/conflux` submodule is maintained separately; do not commit its
ignored lockfile churn upstream.

After verification, the repository workflow is to fast-forward the change branch into
`main`. Fetch and rebase before pushing so the branch includes the latest
`origin/main`.
