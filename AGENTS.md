# open_mower_ros — agent guide

The ROS 2 (ament / colcon) workspace for the Striga mower: **how many packages are examined, built and
excluded is what `./docker/gen-colcon-ignore.sh` prints in its dry run** — the `== examined:`,
`== kept (ament -> built by colcon):` and `== excluded (catkin -> COLCON_IGNORE):` lines. Read those
counts from its output; do not carry them in your head and do not restate them in a header — a number
in a header gets read as a gate even when the prose disclaims it, and the counts move every time a
package is ported.
What the system *is* and how it meets its five neighbours: [README.md](README.md). The MQTT topic
contract: [MQTT.md](MQTT.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log: it names commands,
their expected exit codes, and the one output line that proves each worked.

## Where every command on this page runs

**The repository root is `/ws` inside the container — and the image's shell starts at `/`, not at
`/ws`.** Every block below therefore begins with `cd /ws`. Skip it and the relative paths resolve
against `/`: the generator exits **127** (`No such file or directory`) and the instruments exit **2**
(`can't open file '//tools/check_manifests.py'`). **2 is the dangerous one**: it is the instruments'
own *"could not ask"* code, so a literal reading of the exit-code convention points at a broken tool
when the truth is *you are not where you think you are*.

The one line that does **not** need the `cd` is the runner: `docker/branch-check.sh` cds to its own
repository root itself, which is exactly why that line works from anywhere and the bare ones do not.

## The one branch-verification entry point

This line is owned **here and nowhere else**. Everything about *how* to start a container — bind
source, `--platform`, entrypoint, cleanup — is owned by [docker/AGENTS.md](docker/AGENTS.md); do not
copy it into another page.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws \
  -v "$WS/striga-container/mower_params:/data/mower_params:ro" <image-ref> \
  bash -lc 'cd /ws && ./docker/branch-check.sh --image <the same ref>'
# exit 0. the proving line is the runner's own summary — the step count is printed by the
# script, so it is not carried here:
# BRANCH CHECK PASSED: <n> steps, every one exit 0.
```

The runner's steps, in order: manifests, the ignore-marker dry run, the config census pair, the dev
recipe-vs-image check, the **production recipes vs configure-time source paths** check, the
gitlink preconditions (every submodule the tree declares: populated, and marked if its own manifest
is catkin), the build, package state, the dependency cross-check, the
deployed-params wrap freshness check. **The first non-zero step ends the run**,
exiting with that step's own code, so `1` (the answer is no) stays distinguishable from `2` (could
not ask). **It runs no tests.** The last step is the runner's only host dependency: it reads the
owner's deployed parameter directory, so the `:ro` mount above is **not decoration** — without it
that step exits **2 — could not ask — and stops the run**
(`BRANCH CHECK STOPPED: step 11 (deployed params vs wraps) exit 2`). The step never writes to the
deployed side. If you add a checker, add it to the runner: a check nobody runs is not a gate.
**Read the counts, not just the code:** a green exit from a step that examined nothing is not a pass.

**The submodule rule, one sentence: every gitlink this tree declares has to be populated before the
runner can answer anything about the build, and the runner says so instead of working around it.**
Run `git submodule update --init <path>` for each path the step names. With one empty the step exits
**2 — could not ask** and prints that exact command, rather than skipping: a step that quietly passes
where its subject is absent is not a gate, and the answer must not depend on incidental tree state.
With each one populated the same step creates a `COLCON_IGNORE` **inside** every submodule whose own
manifest is catkin, printing one line per gitlink and then a count line
(`== gitlink preconditions: <n> examined, <n> marked …, <n> not marked`). It covers every gitlink, not
one named path, because a fetched submodule stops the build in two different ways: its own manifest can
declare a package name the workspace already has — the Slic3r fork declares the same package name as
`src/lib/slic3r_wrapper`, so colcon dies with `Duplicate package names not supported` — or its own
manifest can be catkin, in which case colcon configures it and it dies at `find_package(catkin)`. The
only gitlink this tree declares is `src/lib/Slic3r`, the vendored Slic3r fork, which the workspace does
not build; the RTK/NTRIP client is not a submodule in this tree, it is the distro deb pulled by
`open_mower`'s own `<exec_depend>`. A gitlink whose manifest is **not** catkin is printed and left unmarked —
whether such a submodule should be built is a decision, and the printed line is where a reader sees
that nobody made one. Those markers **cannot be committed**: a file inside a submodule belongs to the
fork. `./docker/gen-colcon-ignore.sh --apply` must not be pointed at them either — that writes into a
submodule and reports the superproject as modified; the runner creates them itself, and the production
recipes create their own in the stage that fetches.

**What the clean-tree stamp reads in a populated tree:** once the runner has run, `git status
--porcelain` shows one source-level dirty line per marked submodule, ` M src/lib/<submodule>`, and
those lines *are* the markers. `git checkout -- src/lib/<submodule>` does not remove one and the next
runner run puts it back, so take the stamp either before the runner or expecting those lines. Build
output is a separate matter — see the `.gitignore` note under Build and test.

## Build and test

```bash
cd /ws                                     # the image's shell starts at / — see above
colcon build --merge-install
# exit 0. the proving line is colcon's own — quote it, never a hand-timed number:
# Summary: <n> packages finished [<time>]
# `<n>` is the kept count printed by `./docker/gen-colcon-ignore.sh` in the same tree; read both
# from the same run. No count is carried on this page: they move with every port, and a number
# written here goes false before the next merge does.
# Say, for every build you report, whether it was COLD (build/install/log removed first) or
# INCREMENTAL (reused a previous build tree). The same exit code means different things in the
# two states, and only the cold one proves a fresh clone can build.

colcon test --merge-install --packages-select <pkg>   # NOT the verdict — see the trap below
colcon test-result --verbose             # the verdict's exit code is THIS one's
# exit 0. proving line — read the count, and do not copy it out of a previous run either:
# Summary: <n> tests, 0 errors, 0 failures, 0 skipped
```

**The trap, stated next to the command:** `colcon test` exits **0** even when a package reports test
failures. A gate that reads `colcon test`'s return code is a false green.

**Two more ways this pair lies.** `--merge-install` is not a build-only flag: run `colcon test` without
it against a merged install space and it dies with `The install directory 'install' was created with
the layout 'merged'` and exits **1** — an environment fault, not a code fault. And `colcon test-result`
exits **0** on an empty result set (`Summary: 0 tests, …`): a package with no tests, or a test step
that never ran, is indistinguishable from a passing one. **Read the count, not just the code.**

**A duration without its kind of run is not evidence.** Quote colcon's own summary and say whether the
build was cold or incremental; incremental builds of the same tree are several times faster and must
never be quoted as the cost of a build.

**`.gitignore` in this repository predates colcon and does not cover the build.** It ignores `build/`
and `devel/` — the catkin names — and **not `install/` or `log/`**, which is what `colcon build
--merge-install` writes here. **Never `git add -A` in a tree you have built in**; add the paths you
mean. Removing that output needs a root container, because the container wrote it as root.

## What this page does not cover

- **No tests run inside the runner.** `colcon test` is a separate command, run separately, and its
  verdict comes from `colcon test-result`.
- **The build is not the product working.** A green runner means the instruments agree with the tree.
  The product-form start is red on this branch — see
  [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md).
- **Nothing here checks the image the mower ships.** The runner checks *recipes*: the dev recipe
  against the image it runs in (step 5), and both production recipes against the tree's
  configure-time source paths (step 6). It never builds or inspects a production image, and a
  structural check on a recipe is not a statement that the image it writes contains the planner
  node — that is proven by building it, which is a devops action behind the coordinator's build lock.
- **Formatting is not gated.** `.clang-format` and `.pre-commit-config.yaml` exist in this directory,
  but no formatter is installed on this host or in the dev image. Reviewers check formatting by eye.

## Subsystem pages

Each owns the commands that live in its own directory; none of them restate the lines above.

| page | owns |
|---|---|
| [docker/AGENTS.md](docker/AGENTS.md) | the ignore generator, the container form, container cleanup |
| [docker/dev/ros2/AGENTS.md](docker/dev/ros2/AGENTS.md) | the ROS 2 dev image recipe and dev container |
| [tools/AGENTS.md](tools/AGENTS.md) | the tree-side check instruments in `tools/` |
| [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md) | the launch tree and the launch-side gates |
| [src/lib/ftc_local_planner/AGENTS.md](src/lib/ftc_local_planner/AGENTS.md) | the FTC controller plugin's own harness |
