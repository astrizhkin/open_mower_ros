# open_mower_ros — agent guide

The ROS 2 (ament / colcon) workspace for the Striga mower: **29 packages in the tree, 8 built on this
branch, the rest excluded from the build on purpose.** What the system *is* and how it meets its five
neighbours: [README.md](README.md). The MQTT topic contract: [MQTT.md](MQTT.md).

## The one branch-verification entry point

This line is owned **here and nowhere else**. Everything about *how* to start a container — bind
source, `--platform`, entrypoint, cleanup — is owned by [docker/AGENTS.md](docker/AGENTS.md); do not
copy it into another page.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws <image-ref> \
  bash -lc 'cd /ws && ./docker/branch-check.sh --image <the same ref>'
# exit 0. proving line, copied from the transcript:
# BRANCH CHECK PASSED: 8 steps, every one exit 0.
```

`docker/branch-check.sh` runs 8 steps in order and **the first non-zero step ends the run**, exiting
with that step's own code — so `1` (the answer is no) stays distinguishable from `2` (could not ask).
**It runs no tests.** If you add a checker, add it to the runner: a check nobody runs is not a gate.

## Build and test

```bash
colcon build --merge-install
# exit 0. the proving line is colcon's own — quote it, never a hand-timed number:
# Summary: 8 packages finished [2min 51s]

colcon test --merge-install --packages-select <pkg>   # NOT the verdict — see the trap below
colcon test-result --verbose             # the verdict's exit code is THIS one's
# exit 0. proving line:
# Summary: 11 tests, 0 errors, 0 failures, 0 skipped
```

**The trap, stated next to the command:** `colcon test` exits **0** even when a package reports test
failures. A gate that reads `colcon test`'s return code is a false green.

**Two more ways this pair lies, both seen while writing this page.** `--merge-install` is not a
build-only flag: run `colcon test` without it against a merged install space and it dies with
`The install directory 'install' was created with the layout 'merged'` and exits **1** — an
environment fault, not a code fault, and it looks like a test failure. And `colcon test-result`
exits **0** on an empty result set (`Summary: 0 tests, 0 errors, 0 failures, 0 skipped`): a package
with no tests, or a test step that never ran, is indistinguishable from a passing one. **Read the
count, not just the code.**

**A duration without its kind of run is not evidence.** The line above is colcon's own summary from a
**cold** build in a fresh tree, native amd64, at the SHA on the last line of this file. Incremental
builds of the same tree are several times faster and must never be quoted as the cost of a build.

## What this page does not cover

- **No tests run inside the runner.** Steps 1–8 are manifests, ignore markers, the config census, the
  recipe check, the build, package state, and the dependency cross-check. `colcon test` is a separate
  command, run separately, and its verdict comes from `colcon test-result`.
- **The build is not the product working.** A green runner means the instruments agree with the tree.
  The product-form start is red on this branch — see
  [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md) for which package it names and at
  which commit.
- **Nothing here checks the image the mower ships.** The recipe check inside the runner compares one
  file, `docker/dev/ros2/Dockerfile`, and never `docker/Dockerfile.proxy`.
- **Formatting is not gated.** `.clang-format` and `.pre-commit-config.yaml` exist in this directory,
  but no formatter is installed on this host or in the dev image, so there is no command to put here.
  Reviewers check formatting by eye and say so.

## Subsystem pages

Each owns the commands that live in its own directory; none of them restate the lines above.

| page | owns |
|---|---|
| [docker/AGENTS.md](docker/AGENTS.md) | the ignore generator, the container form, container cleanup |
| [docker/dev/ros2/AGENTS.md](docker/dev/ros2/AGENTS.md) | the ROS 2 dev image recipe and dev container |
| [tools/AGENTS.md](tools/AGENTS.md) | the tree-side check instruments in `tools/` |
| [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md) | the launch tree and the launch-side gates |
| [src/lib/ftc_local_planner/AGENTS.md](src/lib/ftc_local_planner/AGENTS.md) | the FTC controller plugin's own harness |

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
