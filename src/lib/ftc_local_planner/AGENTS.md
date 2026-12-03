# src/lib/ftc_local_planner/ — agent guide

The FTC nav2 controller and goal-checker plugins — the only product plugin built **and tested** on this
branch. What the package is, what each plugin does, and which history commits must not be "fixed" by
accident: [README.md](README.md).

## The package's own harness

Where a script exists, the script is the command. `test/run_harness.sh` owns its scenarios, its
thresholds and its teardown; this page names it and its exit contract and does not retype its body.

```bash
cd /ws                                     # the image's shell starts at /, not at the mount
src/lib/ftc_local_planner/test/run_harness.sh <follow|obstacle|deviation|stock_checker|short_path>
# exit 0 = the scenario's expectation held; 1 = it did not.
# Run inside the dev container with the workspace already built. The script defaults
# WS=/ws and INSTALL=/tmp/wsinstall; pass INSTALL through if you built elsewhere — with
# `colcon build --merge-install` in /ws that is INSTALL=/ws/install.
# exit 0 for `follow`. proving line:
# VERDICT: PASS
# transcript: raw/07-ftc-harness-e4ece25-dev-204-2026-12-03.log
```

**`obstacle` and `deviation` are expected to end with the controller refusing** — a scenario whose
expectation is "the harness saw the refusal" also exits 0. A harness that cannot fail is not a control,
so run at least one of them whenever you run `follow`. The refusal scenario's own line, verbatim from
the same transcript as the line above:

```
REFUSAL: yes — the harness saw the controller refuse
```

transcript: `raw/07-ftc-harness-e4ece25-dev-204-2026-12-03.log`.

## The unit tests

The command and its exit-code trap are owned by the repository root and are **not restated here**:
[../../../AGENTS.md](../../../AGENTS.md). What belongs on this page is only the package name to select
(`ftc_local_planner`) and what this package's suite reported, verbatim, at the SHA below:

```
Summary: 11 tests, 0 errors, 0 failures, 0 skipped
```

transcript: `raw/04-colcon-test-e4ece25-dev-204-2026-12-03.log`.

## What this page does not cover

- **No mowing pass.** `mower_logic` and the coverage planner are not ported on this branch: there is no
  behaviour tree and no `ExePath` client. The harness proves the controller half, inside a test host.
- **The harness feeds `FollowPath` a path directly.** The NavFn planner pick configured in
  `test/config/ftc_planner_server.yaml` is **not exercised** by `run_harness.sh`, and that file carries
  measured defects (plugin lookup name, an integer where a double is declared, a `global_costmap` block
  nested where nothing reads it). Loading the planner is a different run with a different config.
- **`colcon test` for this package covers the gtest suites** (`test_plugin_load.cpp`,
  `test_ftc_goal_checker.cpp`), not the harness scenarios. A green test suite says nothing about the
  follow/obstacle/deviation behaviour, and vice versa.
- **Nothing here proves the plugin is in the product launch tree.** It is reachable through
  `controller_server` in a test host; the product start is red and owned by
  [../../open_mower/launch/AGENTS.md](../../open_mower/launch/AGENTS.md).

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
The `cd /ws` line was added at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03; the harness and the test pair were **not** re-run there — both need a built workspace and the build lock was held by another task — so their exit codes and proving lines still belong to the first SHA — and **QA's independent pass did not run them either**: its report records the build half as not run. The only independent witness any claim on this page has is QA's cwd measurement. Evidence for the cwd fix: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

