# open_mower_ros — agent guide

The ROS 2 (ament / colcon) workspace for the Striga mower: **how many packages the tree holds and
builds is what the instruments print, never what a header carries** — `python3 -B tools/package_state.py
check` prints the package-state count (`CHECK PASS: … (N packages)`), `colcon list --base-paths .`
indexes what colcon will build, and `colcon build` prints its own `Summary:` line. Read the counts
from their output; do not carry them in your head and do not restate them in a header — a number
in a header gets read as a gate even when the prose disclaims it, and the counts move every time a
package is ported. (Until 2026-12-15 the counts also came from `./docker/gen-colcon-ignore.sh`'s dry
run `==` lines; the owner ruling of that date retired the generator — zero catkin manifests and zero
tracked COLCON_IGNORE markers survived it — see `docker/README.md`.)
What the system *is* and how it meets its five neighbours: [README.md](README.md). The MQTT topic
contract: [MQTT.md](MQTT.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log: it names commands,
their expected exit codes, and the one output line that proves each worked.

## Where every command on this page runs

**The repository root is `/ws` inside the container — and the image's shell starts at `/`, not at
`/ws`.** Every block below therefore begins with `cd /ws`. Skip it and the relative paths resolve
against `/`: the instruments exit **2**
(`can't open file '//tools/check_manifests.py'`). **2 is the dangerous one**: the instruments'
own *"could not ask"* code, so a literal reading of the exit-code convention points at a broken tool
when the truth is *you are not where you think you are*. (A relative-path script that no longer
exists — like the retired `docker/gen-colcon-ignore.sh` — exits **127**; that code means *file not
found*, never *check failed*.)

The one line that does **not** need the `cd` is the runner: `docker/branch-check.sh` cds to its own
repository root itself, which is exactly why that line works from anywhere and the bare ones do not.

## The one branch-verification entry point

This line is owned **here and nowhere else**. Everything about *how* to start a container — bind
source, `--platform`, entrypoint, cleanup — is owned by [docker/AGENTS.md](docker/AGENTS.md); do not
copy it into another page.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws <image-ref> \
  bash -lc 'cd /ws && ./docker/branch-check.sh --image <the same ref>'
# exit 0. the proving line is the runner's own summary — the step count is printed by the
# script, so it is not carried here:
# BRANCH CHECK PASSED: <n> steps, every one exit 0.
```

The runner's steps, in order: manifests, the package-state census (pre-build), the
**vendored-serial blob-set check** (the six vendored `serial` library files, bytes AND git modes),
the dev recipe-vs-image check, the **production recipes vs configure-time source paths** check, the
gitlink preconditions (every submodule the tree declares: populated, and what the build does with
its manifest — a catkin pin marked, an ament pin built from its own manifest), the build, package
state. (The eleventh step, the dependency cross-check, was moved OUT
of the repository by the owner ruling of 2026-12-16 — board task-144, "the tools at
src/open_mower/launch/tools might be useful but they should live not in the repository"; it and the
pinned node lists now live at `team/epic/epic-1-ros2/tools/`, and the round driver runs it against
the worktree. The gate did not go away, the step did. Steps 3 and 4 — the config census pair — left the
same way on 2026-12-21, board task-150: "ok, relocate tools/config_census to
team/epic/epic-1-ros2/tools/config_census"; the round driver runs that pair every round against the
worktree too, and the same sentence applies to it verbatim.) **The first non-zero step ends the
run**, exiting with that step's own code, so `1` (the answer is no) stays distinguishable from `2`
(could not ask). **It runs no tests.** Every step reads the tree it is pointed at — the runner has no
host-data dependency and needs no data mount. If you add a checker, add it to the runner: a check
nobody runs is not a gate — and a checker this repository does not ship cannot be a runner step, so
name the round driver that does run it.
**Read the counts, not just the code:** a green exit from a step that examined nothing is not a pass.

**The submodule rule, one sentence: every gitlink this tree declares has to be populated before the
runner can answer anything about the build, and the runner says so instead of working around it.**
Run `git submodule update --init <path>` for each path the step names. With one empty the step exits
**2 — could not ask** and prints that exact command, rather than skipping: a step that quietly passes
where its subject is absent is not a gate, and the answer must not depend on incidental tree state.
With each one populated the same step classifies it, printing one line per gitlink and then a count
line (`== gitlink preconditions: <n> examined, <n> marked …, <n> not marked`). A catkin-manifest pin
gets a `COLCON_IGNORE` **created inside it at build time** — and the step covers every gitlink, not
one named path, because a fetched submodule whose manifest colcon cannot build stops the build. It
stopped this build in two ways, both dated now: the Slic3r fork's old catkin manifest declared the
same package name as `src/lib/slic3r_wrapper`, so colcon died with `Duplicate package names not
supported`; the removed RTK/NTRIP submodule was catkin and colcon configured it to its death at
`find_package(catkin)` — that client is now the distro deb pulled by `open_mower`'s own
`<exec_depend>`. **The normal case flipped on 2026-12-23 (board task-153): the only gitlink this
tree declares is `src/lib/Slic3r`, pinned on the fork's `ros2` branch, whose root manifest is the
ament package `slic3r_wrapper` that this branch BUILDS from its own manifest — in the runner's build
and in the production recipes' own `slic3r` stage. The step prints DECLARED + BUILT for it and marks
nothing.** A pin in any other shape whose package nobody wants built is a decision to write down at
the step, not one to leave to colcon. Markers **cannot be committed**: a file inside a submodule
belongs to the fork. There is no standalone ignore generator left to point at them — the one that
existed was retired by owner ruling 2026-12-15 (board task-139), and it never wrote inside a gitlink
path anyway; where a marker is needed the runner creates it, and the runner's own gitlink step is
where the declared list is audited (dated: the production recipes used to audit the same list in
the stage that fetches — that audit RUN was removed 2026-12-23 by owner ruling, board task-154,
"useless check"). The deleted workspace-side wrapper's build file survives as a
revival cite: `git show 7f9de50:src/lib/slic3r_wrapper/CMakeLists.txt`.

**What the clean-tree stamp reads in a populated tree:** since 2026-12-23 (board task-153) the
runner marks nothing in this tree, so after a runner run `git status --porcelain` shows nothing
about the submodule — its fetched tree answers to its own recorded commit and the runner never
touches it. (Dated era: while the Slic3r pin carried a catkin manifest and the step created a
marker inside it, each marked submodule showed exactly one source-level dirty line
` M src/lib/<submodule>`; `git checkout -- src/lib/<submodule>` did not remove one and the next
runner run put it back, so stamps had to be taken before the runner or expecting those lines. That
era ended with the wrapper.) Build output is a separate matter — see the `.gitignore` note under
Build and test.

## Build and test

```bash
cd /ws                                     # the image's shell starts at / — see above
colcon build --merge-install
# exit 0. the proving line is colcon's own — quote it, never a hand-timed number:
# Summary: <n> packages finished [<time>]
# `<n>` must match the counts printed by `python3 -B tools/package_state.py check` and by
# `colcon list --base-paths .` in the same tree; read all from the same run. No count is carried on
# this page: they move with every port, and a number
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

## Wire names: what a port has to re-derive

A name is two things: the **literal** in the source, and the **wire name** the graph sees. They are the same
string only when nothing between them adds a prefix. For a name that **crosses a package boundary** — one
package publishes it, a different package consumes it — what matters is the wire name, and the literal is not
evidence about it.

**Before porting a name, find out where its old prefix came from.** Three sources, three different duties:

| ROS 1 form | what the port owes it |
|---|---|
| prefix typed by hand into the literal, on a global handle — `advertiseService("xbot_positioning/set_gps_state")` | copy the literal. The wire name is unchanged. |
| the name was produced by a **launch remap** | copy the remap — the `~` drops, that is correct here. The wire name is unchanged. |
| the name was published or subscribed on a **private handle** — `ros::NodeHandle("~")`, or a plugin's per-instance private namespace | **re-derive the wire name yourself, and say where you did it.** The prefix was never written down: it was a property of the handle, which means of the node's *name*. A bare literal carried onto a node created without a namespace keeps its spelling and changes its wire name underneath. |

**The private-handle case is the one that looks like a working graph.** The publisher still publishes — at full
rate, on a name nobody asked for — and no build gate sees it. Write the re-derived prefix into the literal or
add the remap, one or the other, deliberately; then prove the pair at runtime. **A name whose ROS 1 prefix was
the name of a node this tree no longer has** — `move_base_flex` as a navigation host, the `costmap` hosted
*inside* `costmap_2d_node` — is worse again: there the prefix is not a prefix, it is a name that has gone.
Re-derive **both** ends against the replacement's real names; re-deriving only the publisher's end and leaving
the consumer's literal alone gives you one name with an endpoint on each side that never joins.

**Prefer a parameter for a crossing name.** A name the node *declares* and the launch tree sets is repaired by
a launch edit; a name written into a literal in one package and a literal in another is repaired twice, in
code, in the same change, or not at all. Both patterns are already in the tree: `declareEndpointParameters()`
in `src/mower_logic/src/mower_logic/mower_logic.cpp` declares every service and action the node consumes as a
parameter with a default, and `src/open_mower/params/twist_mux_topics.yaml` carries its input topic names the
same way.

**What this rule does not cover: a name inside a package the build does not produce.** Such a name is
**inert** — no node of that package can start, so it cannot mismatch anything, and it must not be reported as
a hazard. Distinguish them by the **package**, never by the name: `tools/PACKAGE_STATE.txt` (generated, read
it rather than restating it) gives every package a state — `ros2-code`, `ros2-msgs`, `interfaces-only`,
`ros1-not-built` — and the `COLCON_IGNORE` marker in the package directory is what excludes it from the build.
Against an image the question is `ros2 pkg prefix <package>` plus what is installed in it: a package with no
executable installed publishes nothing whatever its literals say. Put the package's state next to the name in
any report; an inert name is a note about a future port, not a defect in the current one.

**The runtime proof is one publisher and at least one subscriber on one name** — over a graph that has been
**shown warm**. A zero from a container that just started can be an empty discovery cache, so a zero counts
only after a name you know is live has answered in the same run. The command and its exit-code traps are owned
by [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md), which owns the product-form start; do
not restate them here.

## What this page does not cover

- **No tests run inside the runner.** `colcon test` is a separate command, run separately, and its
  verdict comes from `colcon test-result`.
- **The build is not the product working.** A green runner means the instruments agree with the tree.
  The product-form start is red on this branch — see
  [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md).
- **Nothing here checks the image the mower ships.** The runner checks *recipes*: the dev recipe
  against the image it runs in (step 4), and the production recipes (headless prod, desktop twin,
  proxy) against the tree's
  configure-time source paths (step 5). It never builds or inspects a production image, and a
  structural check on a recipe is not a statement that the image it writes contains the planner
  node — that is proven by building it, which is a devops action behind the coordinator's build lock.
- **Formatting is not gated.** `.clang-format` and `.pre-commit-config.yaml` exist in this directory,
  but no formatter is installed on this host or in the dev image. Reviewers check formatting by eye.

## Subsystem pages

Each owns the commands that live in its own directory; none of them restate the lines above.

| page | owns |
|---|---|
| [docker/AGENTS.md](docker/AGENTS.md) | the container form, container cleanup |
| [docker/dev/AGENTS.md](docker/dev/AGENTS.md) | the dev harness: ROS 2 dev image recipe, dev container, ROS 1 sim runbook |
| [tools/AGENTS.md](tools/AGENTS.md) | the tree-side check instruments in `tools/` — the directory also holds the relocated dev-harness scripts (`smoke.sh`, `sim-up.sh`, `sim-down.sh`, `motion_check.py`, `run.sh`), which are **not** instruments; their status is stated in [tools/README.md](tools/README.md) |
| [src/open_mower/launch/AGENTS.md](src/open_mower/launch/AGENTS.md) | the launch tree, the launch-side gates, and the live endpoint-pair check |
| [src/lib/ftc_local_planner/AGENTS.md](src/lib/ftc_local_planner/AGENTS.md) | the FTC controller plugin's own harness |
