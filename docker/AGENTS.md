# docker/ — agent guide

Image recipes and the container patterns this repository runs under the Docker guard.
`Dockerfile.proxy` is the **production** path and is devops-only; `dev/` is the development harness.
What the directory is, for a human: [README.md](README.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log.

## Where the commands run

**The repository root is `/ws` inside the container, and the image's shell starts at `/`.** A
**relative** path invoked from `/` exits **127** (`No such file or directory`) — that is how a retired
script (like `docker/gen-colcon-ignore.sh`, removed 2026-12-15) or a wrong cwd announces itself — and
the instruments on the other pages exit **2**, their own *"could not ask"* code, for the same
non-defect. The runner script is the one file here that cds itself, so it is cwd-safe from anywhere.

## What replaces the ignore-marker generator (retired 2026-12-15, owner ruling, board task-139)

The set of packages colcon is allowed to see is still **derived from the tree**, never hand-typed —
it is now derived by **colcon's own discovery** instead of a script that pre-wrote markers:

- the kept-package list the recipes scope rosdep with is `colcon list --base-paths . --paths-only`
  (measured set-equal to the retired `--print-kept` at the same commit, in the dev pin AND the prod
  base image: `team/epic/epic-1-ros2/acceptance/T139/raw/02b-colcon-list-paths-devpin.txt` and its
  `-rosbase` twin in the same directory; the fetched-gitlink boundary where
  the rules differ is `02c-fetched-gitlink-boundary.txt` beside them — what keeps the two
  coincident is the recipes' named gitlink treatment (built in its own stage, deleted before the
  main build), checked by runner step 5; dated: the recipes' fetch-stage audit RUN that used to
  re-check the list inside the image build was removed by owner ruling 2026-12-23, board task-154,
  "useless check");
- the runner's pre-build census line (step 2) is `python3 -B tools/package_state.py check`, the
  same instrument step 8 runs, and its package-state list also **hard-fails an exclusion
  conflict** — a package the list calls built while a committed `COLCON_IGNORE` excludes it.

**What was lost with the generator, stated plainly:** its unknown-build-system tripwire (a manifest
with no recognisable build system was *reported*, not silenced) and its stale-marker sweeper (markers
left in ported packages were removed each run). At retirement the tree held zero catkin manifests and
zero tracked markers, so this was dead code; the risk row in [README.md](README.md) carries the
forward-looking consequence.

```bash
cd /ws                                     # the image's shell starts at /
python3 -B tools/package_state.py check
# exit 0. proving lines (counts are the instrument's, printed in the tree you stand in):
# gitlinks descended into (…; source: <source>): <n> <paths>
# CHECK PASS: package-state list matches the tree (<n> packages)

colcon list --base-paths .
# exit 0. one line per package colcon will build, `<name>  <path>  (<build system>)`;
# `--paths-only` prints just the paths (the recipe form). In a FETCHED tree a BUILT pin belongs in
# this list: since 2026-12-23 (task-153) `src/lib/Slic3r  <name>  (ament_cmake)` is expected there.
# What stays a fault is the opposite — a declared gitlink indexed whose package nobody chose to
# build; runner step 6 is where that choice gets printed.
```

**A gitlink is a submodule commit pointer — and since 2026-12-23 (board task-153) the instruments
descend into it.** A path whose entry in the git index is mode `160000` is resolved by that rule,
**whether or not this worktree fetched it** — the contents belong to another repository and vary
between worktrees, so an instrument that keyed on their existence would report a different package
count per worktree. What changed on 2026-12-23 is what the instruments do with the listed paths: the
Slic3r pin now sits on the fork's `ros2` branch and its ROOT manifest is the ament package
`slic3r_wrapper` this branch builds, so `package_state.py` and `check_manifests.py` descend and list
what the pin declares, each printing which role it took (`gitlinks descended into (…)` where the
manifest counts, `gitlinks skipped (…)` where the instrument's subject cannot live under a gitlink).
The unfetched-submodule consequence is stated where it is paid: the census drifts with the row
absent, the drift names `git submodule update --init <path>`, and the runner's gitlink step refuses
an unpopulated pin before the build starts. The set rule lives in
`gitlinks()` in [`../tools/gitlinks.py`](../tools/gitlinks.py) for the Python instruments and in the
gitlink block of [`branch-check.sh`](branch-check.sh) (step 6) for the runner. Both read the
**index**, and where the index is unreachable — a linked worktree bind-mounted into a container has
a `.git` *pointer file* to a host path, so `git ls-files` dies with `fatal: not a git repository` —
they fall back to the committed `.gitmodules` path list. Never to an existence test. Each instrument
prints which source answered, so a count always names the rule behind it. (Colcon itself does NOT
know the gitlink rule: it follows ignore markers. In a fetched tree an unmarked submodule IS
indexed — `02c-fetched-gitlink-boundary.txt` in the T139 raw/ directory — which since 2026-12-23 is
exactly what this branch wants for its built pin, and is why runner step 6 distinguishes built pins
from marked ones rather than marking everything.)

Markers, where a pin needs one, come from the invocation that builds that tree — the runner creates
them at step 6 for catkin pins only; the dev-side gitlink step is where the declared list gets
audited (dated: the production recipes used to audit their own list in the stage that fetches —
that fetch-stage audit RUN was removed 2026-12-23 by owner ruling, board task-154, "useless
check") — and a marker there **cannot be committed**: it shows up as exactly one dirty
` M src/lib/<submodule>` line that belongs to no repository. The pin this tree declares today is
built, not marked, so a runner run leaves no such line.

## The container form

The form, not any particular command run inside it:

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga     # the docker-daemon view, TEAM.md §1.1
docker run --rm --platform linux/amd64 -v "$WS/wt-<id>":/ws <image-ref> \
  bash -lc 'cd /ws && uname -m'
# exit 0. proving line:
# x86_64
```

```bash
docker rm -f omqa-<task> ; docker network rm omqa-<net>    # the cleanup pair
# exit 0 each. Each command echoes back the name it removed, so the proving line is the FORM —
# your own name on that line and nothing else.
# the check that the pair worked is the empty result of:
#   docker ps -a --filter name=omqa-<task> --format '{{.Names}}'
#   docker network ls --filter name=omqa-<task> --format '{{.Name}}'
```

Four rules this page owns:

- **No image id is hard-coded into a command line.** The image is an **argument** to the command, so a
  page can tell you what to run without freezing a build into it. A floating multi-arch tag has
  resolved to arm64 on this host, so pass `--platform` on every single invocation and say which
  architecture your evidence describes.
- **The image's entrypoint sources `/opt/ros/jazzy/setup.bash` before it runs your command.** Override
  it — `--entrypoint sleep`, the long-lived-container pattern — and every later step must source the
  environment itself. `docker/branch-check.sh` recognises one shape of that failure: when its build
  step exits **126 or above** it prints that this is an **environment fault, not a code fault**, and
  points at the sourcing rule. **But ≥126 is not the only shape, and the code alone will not save
  you.** In a real tree with nothing sourced the build dies on `ament_cmake` and prints `Summary: 0
  packages finished` with exit **1**; in a tree with no packages at all it prints the same summary
  with exit **0**. Same summary, three different codes (0, 1, ≥126) depending on how the environment
  failed. **Read the count, then name which kind of fault you are reporting.**
- **`--env-file` does not strip quotes.** Re-declare the variable with `-e` after `--env-file`, where
  the last value wins. Never edit the owner's env file to make a run pass.
- **Owner-owned data mounts are read-only.** The only owner-owned directory any harness in this tree
  bind-mounts is `striga-container/mower_params/`, and it is mounted `:ro`: every consumer of
  `PARAMS_PATH` is a reader (`rosparam command="load"` / `--params-file`), and a harness that could
  write those files would be both suspect and witness.
  `ros_home/` fixtures are copied in with `docker cp`, never mounted; `ROS_HOME` / `RECORDINGS_PATH`
  stay inside the container. If you add a mount of any owner-owned path, it is `:ro` unless you can
  name the code that writes there, and then the mount needs a comment naming that writer.

## Headless QA vs interactive desktop

- **QA runs headless, from the prod image.** The bench form is
  `striga-container-ros2/bench/` (compose under the guard): broker + graph + MQTT contract checks. A QA run
  installs nothing and watches nothing through a GUI; the instrument prints the verdict.
- **Interactive observation is the desktop image's job** (`docker/Dockerfile.omdebug` — the twin of
  the prod recipe; owner branch-audit ruling 2026-12-15 gave it that name, board task-140, replacing
  the file formerly called `Dockerfile.desktop-prod-ros2`; tag `omar-devopsbuild-omdebug:*` — the tag
  matched the recipe name before the twin took it, built by devops under the build lock): the PROD
  recipe with its
  `BASE_IMAGE` set to `osrf/ros:jazzy-desktop-full` plus the gazebo/PlotJuggler names joined INLINE to
  the assemble-stage apt layer that installs the ros-* closure — since 2026-12-26 (owner answer O-4,
  board task-158) that is **three** name lines: `ros-jazzy-ros-gz`, `ros-jazzy-plotjuggler`,
  `ros-jazzy-plotjuggler-ros`; the OSRF apt-repo keyring/sources RUNs and the `gz-harmonic` name the
  owner had added at `3a53083` were **removed** by the same answer — the desktop base already vendors
  the gz stack at the pin (T155 §2: gz-sim 8.11.0 live; OSRF 8.16 shadowed; the twin renders headless
  with zero OSRF debs, T155 raw/24) and the fresh apt-candidate leg resolved every ros_gz key from the
  base alone (acceptance/T158 raw/20; drift gates A+B re-derived EMPTY, acceptance/T158 raw/01–02).
  (PlotJuggler dated: merged 2026-12-23 by owner
  ruling, board task-154 — "plotjuggler must be installed before any build begin at the step where
  other ros packages are installed without additional apt-get update step" — replacing the task-109
  round's separate end-of-file apt layer; the desktop metapackage
  carries none — measured preprobe). It runs the identical build stages and keeps the
  prod entrypoint/env contract, and it is what the bench pins. A desktop image is never the image
  a gate or an acceptance line runs against.
- **Owner override on record** (board task-109, 2026-12-11): an earlier ruling on this page said no
  desktop-full base dependency on this line. The owner overrode it — "we need this image to be build
  from osrf/ros:jazzy-desktop-full" — and that ruling stands. Measured size facts: the base is
  4.59 GB (`osrf/ros:jazzy-desktop-full` 0.11.0) vs the prod base 888 MB; the built image is
  **6.4 GB vs the prod pin 4.18 GB (+2.2 GB docker-reported)**, because the fatter base pre-ships most
  build deps and the workspace layer shrinks accordingly. Lineage: the noetic-era omdebug recipe on
  the ROS 1 line (`docker/Dockerfile.omdebug` there) had `osrf/ros:noetic-desktop-full` as its base —
  this twin is that shape translated to Jazzy, and it took the era name on this branch per the same
  owner's branch audit (2026-12-15); the ROS 1-line file of that name is no longer on this branch.
- The thin variant `docker/Dockerfile.omdebug-ros2` (FROM the dev pin + apt GUI closure, image
  `de3c3119…` 2.93 GB docker-reported) was a **toolchain-family** member — dev pin, not the shipping
  install — superseded for bench use by the desktop twin, and **deleted from this branch by the owner
  ruling of 2026-12-15** (board task-140: "can be deleted if it is old and unused"; evidence task-85
  in the epic). Do not confuse it with `docker/Dockerfile.omdebug`, which is the desktop twin of the
  **prod** recipe, not a dev-pin derivation.
- PlotJuggler on Jazzy: the desktop twin installs **both** `ros-jazzy-plotjuggler` and
  `ros-jazzy-plotjuggler-ros` — since the owner ruling of 2026-12-23 (board task-154) as two name
  lines inside the assemble-stage apt RUN (no second `apt-get update`, installed before the main
  build), no longer as a separate addendum apt layer; the `-ros` plugin name itself is owed to
  **OWNER ORDER 2026-12-11**
  ("it was present in original Dockerfile.omdebug"); lineage parity with the ROS 1 line's noetic-era
  omdebug recipe, which added `ros-noetic-plotjuggler-ros` over its desktop-full base.
  The task-109 exclusion rationale is superseded — do not resurrect it. Still NOT rqt-plot territory
  (task-85 precedent stands).
- Executed 2026-12-15 (board task-140) — this was the task-109 flag-not-fix proposal: the twin
  `docker/Dockerfile.omdebug` is in `DEFAULT_RECIPES` in `tools/recipe_source_delete_check.py`, so
  runner step 5 covers it automatically; no explicit `--dockerfile` needed anymore.

## What this page does not cover

- **The branch-verification invocation is not here.** It is one line and it is owned by the repository
  root, [../AGENTS.md](../AGENTS.md). This page owns the *form*; the runner is not repeated here.
- **The dev image build is not here.** It lives in
  [dev/AGENTS.md](dev/AGENTS.md), and rebuilding needs the coordinator's authorisation.
- **The launch-side instruments are not here — and since 2026-12-16 they are not in this repository
  at all.** The dependency cross-check (`dep_crosscheck.py`) and the pinned node lists it reads were
  moved out by owner ruling (board task-144) to `team/epic/epic-1-ros2/tools/`, where the round
  driver runs them; they were runner step 11 until then. The config census pair (`census.py`,
  `plain_reads.py`, `fixture.py`, `census.json`) left the same way on 2026-12-21 (owner ruling, board
  task-150) to `team/epic/epic-1-ros2/tools/config_census/`, where the round driver runs it every
  round; it was runner steps 3 and 4 until then. In both cases the gate did not go away, the step did,
  and the runner's step count is its own to print (§2.2) — this page carries none. The
  instruments that read the live graph (`expected_nodes.py`, `env_parity.py`, `ready_gate.py`) were
  already outside the repository, in the harness area at `team/tools/launch/` (`TEAM.md` §5 rule 19).
- **The guard's rules are not here** — what a container may and may not do is `TEAM.md` §1.2. Nothing
  on this page works around it, and `docker exec` into a container you did not start through the guard
  is not available on this host: use `docker run --rm` plus a bind mount.
