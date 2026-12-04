# open_mower_ros — agent guide

The ROS 2 (ament / colcon) workspace for the Striga mower: **29 packages in the tree, 9 built on this
branch, the rest excluded from the build on purpose.** What the system *is* and how it meets its five
neighbours: [README.md](README.md). The MQTT topic contract: [MQTT.md](MQTT.md).

## Where every command on this page runs

**The repository root is `/ws` inside the container — and the image's shell starts at `/`, not at
`/ws`.** Every block below therefore begins with `cd /ws`. Skip it and the relative paths resolve
against `/`. Measured, verbatim, from `raw/13-wrong-cwd-failure-codes-e4ece25-dev-204-2026-12-03.log`:

```
bash: line 1: ./docker/gen-colcon-ignore.sh: No such file or directory
python3: can't open file '//tools/check_manifests.py': [Errno 2] No such file or directory
```

The first exits **127**, the second **2**.

**2 is the dangerous one**: it is the instruments' own *"could not ask"* code, so a literal reading of
the exit-code convention points at a broken tool when the truth is *you are not where you think you
are*. That wrong-code coincidence is documented here rather than left to be rediscovered.

The one line that does **not** need the `cd` is the runner: `docker/branch-check.sh` cds to its own
repository root itself (`docker/branch-check.sh:68`), which is exactly why that line works from
anywhere and the bare ones do not.

## The one branch-verification entry point

This line is owned **here and nowhere else**. Everything about *how* to start a container — bind
source, `--platform`, entrypoint, cleanup — is owned by [docker/AGENTS.md](docker/AGENTS.md); do not
copy it into another page.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws \
  -v "$WS/striga-container/mower_params:/data/mower_params:ro" <image-ref> \
  bash -lc 'cd /ws && ./docker/branch-check.sh --image <the same ref>'
# exit 0. proving line, copied from the transcript:
# BRANCH CHECK PASSED: 8 steps, every one exit 0.
# transcript: raw/02-branch-check-e4ece25-dev-204-2026-12-03.log
# re-run by a stranger on 2026-12-04 at 89ed705 (branch task/240-agents-page-refresh, cut from
# ros2_dev @ d7ca4b7): same line, steps 1-8 each EXIT=0; step 2 kept 9 packages, step 6 printed
# the build summary quoted under *Build and test* below — cold, fresh tree, native amd64.
# BRANCH CHECK PASSED: 8 steps, every one exit 0.
# transcript: raw/08-branch-check-89ed705-arch-240-2026-12-04.log
# The 8-step line above is the pre-task-244 text, true at its trees (e4ece25, 89ed705, and QA's
# 8/8 at 863d133 on 2026-12-04). From task-244 (branch task/244-deployed-params-ros2) the runner
# declares **9 steps** — step 9 is `deployed_params_check.py`, and the ro-mount in the line above
# is **its host dependency, not decoration**: without it step 9 exits **2 — could not ask — and
# stops the run** (measured: `BRANCH CHECK STOPPED: step 9 (deployed params vs wraps) exit 2`,
# transcript: raw/08-branch-check-no-mount-rc2-7dc93a3-dev-244-2026-12-04.log). The mounted
# directory is the owner's deployed parameter data (`striga-container/mower_params/`, read-only,
# exists on this host only); the step never writes to it.
# Re-quoted from dev-244's own run at 7dc93a3 (this branch, cut from ros2_dev @ 863d133,
# forge-confirmed by anonymous-HTTPS ls-remote at run time), cold fresh tree native amd64,
# step 6 `Summary: 9 packages finished [2min 48s]`, step 9 `examined 2 wraps … VERDICT: PASS`:
# BRANCH CHECK PASSED: 9 steps, every one exit 0.
# transcript: raw/07-branch-check-9steps-7dc93a3-dev-244-2026-12-04.log
```

`docker/branch-check.sh` runs 9 steps in order (8 at every tree before task-244; the 8-step lines
above keep their own trees) and **the first non-zero step ends the run**, exiting
with that step's own code — so `1` (the answer is no) stays distinguishable from `2` (could not ask).
**It runs no tests.** If you add a checker, add it to the runner: a check nobody runs is not a gate.
**Read the counts, not just the code:** the runner's own summary line names what it examined, and a
green exit code from a step that examined nothing is not a pass — see the same warning under
*Build and test* below, and the entrypoint rule in [docker/AGENTS.md](docker/AGENTS.md).

## Build and test

```bash
cd /ws                                     # the image's shell starts at / — see above
colcon build --merge-install
# exit 0. the proving line is colcon's own — quote it, never a hand-timed number:
# Summary: 9 packages finished [2min 49s]
# transcript: raw/08-branch-check-89ed705-arch-240-2026-12-04.log
# That line is step 6 of the runner block above — the same command, run cold in a fresh tree at
# 89ed705 (branch task/240-agents-page-refresh, cut from ros2_dev @ d7ca4b7). The 8-package line
# this page used to quote was colcon's summary at e4ece25 (branch ros2_dev), before the costmap
# layer port merged at 9f18765 (branch ros2_dev) and made the kept count 9.

colcon test --merge-install --packages-select <pkg>   # NOT the verdict — see the trap below
colcon test-result --verbose             # the verdict's exit code is THIS one's
# exit 0. proving line:
# Summary: 11 tests, 0 errors, 0 failures, 0 skipped
# transcript: raw/04-colcon-test-e4ece25-dev-204-2026-12-03.log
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
**cold** build in a fresh tree, native amd64, at `89ed705` (branch `task/240-agents-page-refresh`,
cut from `ros2_dev @ d7ca4b7` — forge-confirmed by anonymous-HTTPS `git ls-remote` at run time).
Incremental builds of the same tree are several times faster and must never be quoted as the cost
of a build.

**`.gitignore` in this repository predates colcon and does not cover the build.** It ignores `build/`
and `devel/` — the catkin names — and **not `install/` or `log/`**, which is what `colcon build
--merge-install` writes here. Measured the hard way: a build in a worktree followed by `git add -A`
staged 45 files of `install/` and `log/` for commit. **Never `git add -A` in a tree you have built
in**; add the paths you mean. Removing that output needs a root container, because the container wrote
it as root.

## What this page does not cover

- **No tests run inside the runner.** Steps 1–9 are manifests, ignore markers, the config census, the
  recipe check, the build, package state, the dependency cross-check, and the deployed-params wrap
  freshness check. `colcon test` is a separate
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
Re-verified cold from page text alone at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03. **What that pass ran, block by block:** the ignore-generator dry run from [docker/AGENTS.md](docker/AGENTS.md); the five instruments from [tools/AGENTS.md](tools/AGENTS.md); the four gates and the stub start from [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md); and the `cd /ws` lines those pages carry — **15 commands in total, all exit 0**, every proving line those blocks claim present byte-for-byte in one transcript. **This page's own two commands were not in it.** The only line `AGENTS.md` contributed to that pass is its `cd /ws`. The runner line and the `colcon build` / `colcon test` pair were verified **by me, this page's author, at `e846077`** — and by this migration's own rule a command verified only by the person who wrote the sentence about it is not verified, so **the runner line is still waiting for a stranger to re-run it**, and the build pair additionally needs a built workspace that the cold pass did not have. Read no part of this page as covered by the cold pass. **Who ran it: me, this page's author.** The independent pass is QA's — `team/epic/epic-1-ros2/acceptance/task-213/run.md` (session `qa-213`, 2026-12-03) ran the pages' own blocks verbatim at `task/204-agents-wave1 @ e3f4ddb`, in its own scratch copies, and reported 15 non-build command lines all exit 0 and 29 quoted output lines with 0 unmatched. That pass, not mine, is what the non-build claims on these pages rest on: a command verified only by the person who wrote the sentence about it is not verified. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

**task-240 addendum (arch-240, architect, 2026-12-04):** the package count above is now **9**, and the build-summary line is my own run — `./docker/branch-check.sh --image <id>` in a fresh container (image id `sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`, `--platform linux/amd64`, `docker run --rm` + bind mount of my own worktree) at `89ed705` (branch `task/240-agents-page-refresh`, cut from `ros2_dev @ d7ca4b7`, forge-confirmed):
- `BRANCH CHECK PASSED: 8 steps, every one exit 0.` — steps 1–8 each `EXIT=0`, and step 2 prints `== kept (ament -> built by colcon):    9` (transcript: raw/08-branch-check-89ed705-arch-240-2026-12-04.log);
- `Summary: 9 packages finished [2min 49s]` — cold, fresh tree, native amd64 (transcript: raw/08-branch-check-89ed705-arch-240-2026-12-04.log);
- the old `Summary: 8 packages finished [2min 51s]` (raw/01-colcon-build-cold-e4ece25-dev-204-2026-12-03.log) stays true where it was measured — `e4ece25`, branch `ros2_dev` — and has been replaced, not kept unlabelled; the ninth built package arrived with the costmap layer port merge `9f18765` (branch `ros2_dev`).

That is the stranger's re-run the paragraph above says the runner line was waiting for: I did not write this page (its author is dev-204), and it ran at a different tip than the page was verified at — the runner's declared step count is still 8 at `d7ca4b7`. **Not re-run by this pass:** the `colcon test` pair — the `Summary: 11 tests` line (raw/04-colcon-test-e4ece25-dev-204-2026-12-03.log) stays quoted at `e4ece25` and is **not** re-verified at the current tip (the vendored layer packages that carry the ninth built package declare no test hooks in their `CMakeLists.txt` — checked by reading, not by running — so 11 is plausible but unmeasured here); the product-form start; arm64. Build output (`build 213M`, `install 81M`, `log 1.5M`) removed through a root container; `df /` before the run and after cleanup both `97% used, ~3.8 G free`. The SHAs cited in this addendum — `d7ca4b7`, `9f18765`, `e4ece25`, `e846077`, `1c00501`, `e3f4ddb` — are all reachable from `ros2_dev` (`git merge-base --is-ancestor`, 2026-12-04).

