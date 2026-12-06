# ROS 2 dev container

Dev-only. Nothing here is installed on a mower, and nothing here is part of the
production image path — that is `docker/Dockerfile.proxy`, built by Gitea Actions,
devops scope. Do not "improve" this file into that path or the reverse.

## Which machine the examples below describe

**The examples in this file that carry `--platform linux/arm64` describe the Pi, not the team's working
host.** The host most of this project is developed on is native **amd64**, and the image every agent page
pins is the **amd64** build of this recipe — **read its id from
`team/epic/epic-1-ros2/artifacts/image-pins.md`; do not copy an id out of a page.** This section used to
name the pinned id here, and that id is now **gone from this host**: `docker image inspect
sha256:14ec69b28c4e…` exits **1** with `Error response from daemon: No such image` (measured 2026-12-06,
`team/epic/epic-1-ros2/artifacts/task-290/raw/13-stale-pin-id-missing.txt`). An id quoted in prose rots
faster than the recipe it describes; the pins page is where the pairing is kept.

**How to refer to an image so you get the one you mean:** pass the image as an **argument holding an id
read from the pins page**, and pass `--platform` anyway. To check what a *name* currently answers with:

```bash
docker image inspect --format '{{.Id}} arch={{.Architecture}} tags={{.RepoTags}}' striga-ros2-dev:jazzy
# exit 0, measured 2026-12-06 on the amd64 host. The proving line names the architecture the NAME
# currently resolves to — here, the wrong one for this host:
# sha256:0ed07b4c83e5… arch=arm64 tags=[striga-ros2-dev:jazzy]
```

Two traps, both measured on this host in that same run:

- **the floating tag is the other architecture here.** `striga-ros2-dev:jazzy` resolves to an **arm64**
  image; the amd64 build of this recipe sits under the sibling tag `striga-ros2-dev:jazzy-amd64`. A tag is
  a convenience that **moves** — the pins page records it being moved onto a new id on 2026-12-06 — so
  **the id is the pin** and `--platform` is stated regardless.
- **a name-filtered listing hides the image you are asking about.** The id that tag moved off
  (`9d7b0eeb20d8…`) is still present on the host, **untagged**, and
  `docker images --filter reference=striga-ros2-dev*` prints two rows without it:
  `striga-ros2-dev:jazzy 0ed07b4c83e5` and `striga-ros2-dev:jazzy-amd64 a41bcaf095f5`.
  `docker image inspect <id>` returns the untagged one. **A name is not an address.**

So: pass `--platform` on every single invocation and say which architecture your result describes. arm64
is verified by a dispatched Gitea Action run by devops, or on the Pi itself — **never by an emulated
build on the amd64 host**, which is a different measurement wearing the same clothes.

Two consequences, each detailed where it belongs. `run.sh` as written starts
`--platform linux/arm64`, bind-mounts the **shared** checkout read-write, and ends in a `docker exec`, so
on the guarded host it is not runnable as-is (board `task-205` carries the script fix). And the
`docker exec` channel is not something to build a workflow on here — both of its failure shapes are
measured in the run section below, not repeated here. The agent pages drive this image with
`docker run --rm` plus a bind mount, which has no such channel to fail through. The agent page for this
directory, [AGENTS.md](AGENTS.md), describes what the current host actually runs.

## The distro is a build argument — and the current default is Jazzy

**Decision, 2026-12-01 (owner, from the Pi run): `ROS2_DISTRO=jazzy` is the default.
This supersedes the 2026-11-30 preference for Lyrical.** It is still a build
argument and nothing in the tree branches on it — that is what makes "for now"
safe.

Why it flipped, measured on native arm64 rather than inferred:

- **Both** images build clean on the Pi and **both** report `ros2 doctor`
  "All 5 checks passed". The Lyrical `network` failure the team had been carrying
  was a QEMU artifact, not a property of the distro (see the emulator section at the
  bottom of this file).
- With neither distro blocked on our hardware, the choice collapses to packaging —
  and **Jazzy has `grid_map` and `serial_driver` as arm64 apt packages; Lyrical does
  not.** That was the entire price of Lyrical.
- Jazzy keeps the **C++17 floor**, so the seven packages with the standard flag
  commented out are not forced into C++20 before anyone has decided to.

**Do not delete the lyrical leg.** It is the rehearsal for the 2029 move and it
costs one build argument. Keep building it occasionally; a rehearsal that has not
been run recently is not a rehearsal.

One observation from the Pi, not a failure but worth knowing before someone reads a
check they trust: Lyrical's `ros2 doctor` printed roughly **85 "package has been
updated to a new version" warnings** against Jazzy's **1**. Same verdict, very
different noise floor, and it hints the Lyrical base sits further behind the apt
index at build time. If a future doctor run on Lyrical shows a new error, count it
against that background before treating it as a signal.

Both bases publish `linux/arm64/v8` on Docker Hub, and **on the Pi** this container is built and
run on **arm64** on purpose: the Pi runner is the only place the production image is built, so a
dev container that only worked on amd64 would hide arm64 breakage until it was expensive. On the
amd64 host the same recipe is built for `linux/amd64` — see "Which machine the examples below
describe" above.

## Build

The build context is this directory, not the repository root. The image copies
nothing in — the checkout is bind-mounted at run time — and the tree carries
~200 MB of `build/`+`devel/` with no `.dockerignore` to exclude it, so a
repo-root context would upload all of that for nothing.

`DOCKER_BUILDKIT=0` is required on this host, for the same reason the ROS 1 dev
image build uses it: BuildKit wants to start a `buildx_buildkit_default`
container, and the container guard refuses anything it did not create.

**The build command for this host is owned by [AGENTS.md](AGENTS.md)** — amd64, `DOCKER_BUILDKIT=0`, with
its exit code and proving line — and a rebuild is the coordinator's batched decision, not a step a task
takes for itself. The pair below is the **Pi's arm64 build**, kept because the distro decision above was
made there:

```bash
# THE PI. Do not run these on the amd64 host: an emulated arm64 build is banned for day-to-day work
# (TEAM.md §4.5), and `-t striga-ros2-dev:jazzy` writes the tag that an amd64 session then resolves to an
# arm64 image — see "Which machine the examples below describe". If this pair is run anywhere, it is run
# on the Pi and its output is arm64 evidence only.
DOCKER_BUILDKIT=0 docker build --platform linux/arm64 \
  --build-arg ROS2_DISTRO=jazzy \
  -t striga-ros2-dev:jazzy docker/dev/ros2

DOCKER_BUILDKIT=0 docker build --platform linux/arm64 \
  --build-arg ROS2_DISTRO=lyrical \
  -t striga-ros2-dev:lyrical docker/dev/ros2
```

What you get on top of `ros:<distro>-ros-base`: `colcon` +
`colcon-common-extensions` (stated explicitly rather than inherited), `ros2doctor`,
`rmw-cyclonedds-cpp`, `git`, and an updated `rosdep` index. Nothing is built into
the image and nothing from the checkout is copied in.

## Run — the container form belongs to [`../../AGENTS.md`](../../AGENTS.md)

**That page owns the form — bind source, `--platform`, entrypoint, cleanup — and this page does not
restate it.** What is owned here is the two discovery settings below, and the reason this container used
to look different from every other container on the branch.

The old shape was `-d --entrypoint sleep … infinity` plus a `docker exec` for every later command,
because a fresh checkout has no install space to source and you were meant to build inside the long-lived
container and come back to it. On this host each part of that shape fails in a different way, which is why
it is gone rather than softened:

- **The exec channel is not something to depend on here.** Measured 2026-12-06: the first
  `docker exec` against a long-lived container this session had just started through the guard exits **1**
  (`read unix @->/run/guard/guard.sock: read: connection reset by peer`) and the retry answered; a
  container this session did not start through the guard is refused by name. The short-lived form below
  has no such step to fail at.
- **`docker rm -f` is not a cleanup, and `omdev2` is not a name.** The old block opened with
  `docker rm -f omdev2`, which removes whichever container *another session* started under that shared
  name, and a container started without `--rm` leaves its anonymous volumes behind when it is cleared by
  hand (`TEAM.md` §4.5). Use `--rm` and a task-scoped container name — the cleanup pair is owned by
  `docker/AGENTS.md`.
- **`-v $WS/src/open_mower_ros:/opt/open_mower_ros` mounted the shared checkout read-write into a root
  container.** That is exactly how root-owned build output lands in a tree another agent is building in
  (`TEAM.md` §7.4). Mount the tree **you** are working in — your own worktree — and mount it `:ro` when
  the command writes nothing.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga   # the docker-daemon view, TEAM.md §1.1
export DEV_IMAGE="<the current dev pin id, read from team/epic/epic-1-ros2/artifacts/image-pins.md>"
# the image is an ARGUMENT: no command line on this page freezes a build into itself. Forgetting the
# argument fails rather than guessing — an empty image reference exits **125** with
# `docker: invalid reference format` (measured 2026-12-06, `…/task-290/raw/20-empty-image-ref.txt`);
# a wrong id from the same argument would not, which is why the id is read, not remembered.

# read-only probe — the command writes nothing, so the mount says so
docker run --rm --name omdev2-<task>-probe --platform linux/amd64 \
  -e ROS_DOMAIN_ID=42 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$WS/wt-<id>":/ws:ro \
  "$DEV_IMAGE" bash -lc 'cd /ws && uname -m && \
    echo "ROS_DOMAIN_ID=$ROS_DOMAIN_ID ROS_AUTOMATIC_DISCOVERY_RANGE=$ROS_AUTOMATIC_DISCOVERY_RANGE" && \
    ros2 doctor --report'
# exit 0 — run 2026-12-06 on this host against the amd64 pin, container omarch-290-probe.
# Proving lines, copied from
# team/epic/epic-1-ros2/artifacts/task-290/raw/06-probe-uname-domain-doctor.txt:
# x86_64                                                     ← the architecture that answered
# ROS_DOMAIN_ID=42 ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
# processor        : x86_64                                 ← doctor's own PLATFORM INFORMATION
# distribution name      : jazzy
```

```bash
# the writing form: ONE invocation, because there is no exec channel to come back through — the build and
# the thing that needs its install space share a shell. Output lands in the tree you mounted: your own
# worktree, where root-owned build output is yours and nobody else's.
docker run --rm --name omdev2-<task>-build --platform linux/amd64 \
  -e ROS_DOMAIN_ID=42 -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v "$WS/wt-<id>":/ws \
  "$DEV_IMAGE" bash -lc 'cd /ws && <the build> && source install/setup.bash && <what needs it>'
```

**The second block is a shape, not a command this page has run** — builds and their gates belong to the
repository-root page, [../../../AGENTS.md](../../../AGENTS.md); the probe above is what this page actually
executed. `/ws` is where every command on this branch expects to stand; the old block used the ROS 1
container's `/opt/open_mower_ros`, and a page that mounts one path while its commands assume another is
how a `127` gets read as a code failure.

**Environment, so nobody re-adds a `source` line that is already done for them:** the image's entrypoint
is `source "/opt/ros/$ROS_DISTRO/setup.bash" --` then `exec "$@"` (measured by reading `/ros_entrypoint.sh`
in the pinned image, `…/task-290/raw/14-image-entrypoint.txt`), so a short-lived run starts with the distro
environment in place and needs only `install/setup.bash` on top, in the same invocation. Override the
entrypoint and every later step has to source the environment itself — that rule and its exit-code shapes
are owned by `docker/AGENTS.md`.

`run.sh` still exists for one reason that survives all of this: it **sets and prints** the two discovery
settings, and dropping them is silent. **It is not runnable on this host as it stands** — its
`docker rm -f omdev2`, `--platform linux/arm64`, shared-checkout mount and final `docker exec` lines are
the four failures above, and board `task-205` carries the fix. Until that lands, copy the `-e` settings,
not the script.

## Discovery: domain, range, and what actually collides

Two settings, set by the `docker run` blocks above and printed by `run.sh`:

| setting | value here | why |
|---|---|---|
| `ROS_DOMAIN_ID` | **42** | keeps this graph off the DDS domain every ROS 2 tutorial, CI job and other person's container defaults to (0). |
| `ROS_AUTOMATIC_DISCOVERY_RANGE` | **LOCALHOST** | the graph does not announce itself onto the LAN at all. |

**What the hazard actually is — and what it is not.** `ros2/rmw_fastrtps#797`
("Running a subscriber on Humble with publishing from Jazzy / Rolling uses up all
memory", Jan 2025) documents a **ROS 2 ↔ ROS 2, cross-distro** failure: an older
Fast DDS participant can be driven to OOM by discovery traffic from a newer one on
the same domain and network — `ros2 topic list` from the newer side is enough to
trigger it. A maintainer in that thread gives exactly the two mitigations above
(`ROS_DOMAIN_ID`, or `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST`), and the reporter
notes the domain split "only makes it less likely", which is why both are set.

**ROS 1 is not a DDS participant.** Noetic discovery runs through the rosmaster, not
RTPS, so `omdev` does not have a domain id to conflict with and "ROS 1 and ROS 2 are
both on domain 0" is not, by itself, the collision in that issue. What is real:

- this container and **any other ROS 2 graph on the host** — a future ROS 2 sim, a
  second developer's container, a CI job — share domain 0 by default;
- the ROS 1 and ROS 2 graphs cannot see each other at all (no bridge for Jazzy), so
  the risk between them is not cross-talk but **silence mistaken for evidence**;
- if a second ROS 2 graph is added to this project it must get its own id — the
  reservation here is **42 for the dev graph; 43 reserved for a future ROS 2 sim
  graph**. Nobody else should be on 42 or 43.

These are dev-container settings. They are deliberately **not** in any production
launch file and **not** in the owner's env files.

## The trap to know before the first build

`catkin_make` writes `build/` and `devel/` at the top of the checkout. `colcon build`
writes `build/`, `install/` and `log/` at the top of whatever directory you run it
in. **`build/` is the same name and the two are not the same thing** — running
colcon at the top of the ROS 1 tree will scribble over the catkin build tree and
produce a failure that looks like a code problem.

Build ROS 2 packages in their own workspace, or point colcon's outputs elsewhere — and note the shape: the
checkout is mounted **read-only** and the outputs are written **inside the container**, so nothing lands
in any tree:

```bash
# SHAPE, not a command this page has run: this is a build, so it is the coordinator's lock and the root
# page's verified build line, not something to paste from here (TEAM.md §6.2,
# ../../../AGENTS.md). What this block demonstrates is the mount discipline, which is this page's.
docker run --rm --name omdev2-<task>-stage --platform linux/amd64 \
  -v "$WS/wt-<id>":/ws:ro \
  "$DEV_IMAGE" bash -lc 'mkdir -p /tmp/ros2_ws && cd /tmp/ros2_ws && \
    colcon build --paths /ws/src/lib/<pkg>'
```

A ROS 1 tree and a ROS 2 tree are not one build. The milestone ports package by
package; a package that has been ported builds under colcon, the rest under catkin,
and each keeps its own output directories.

## RMW options

| RMW | status here | note |
|---|---|---|
| `rmw_fastrtps_cpp` | in the base image, the default | `RMW_IMPLEMENTATION=rmw_fastrtps_cpp` |
| `rmw_cyclonedds-cpp` | **installed by this Dockerfile** | `RMW_IMPLEMENTATION=rmw_cyclonedds_cpp`, tuning via `CYCLONEDDS_URI` |
| `rmw_zenoh_cpp` | not installed | needs its own decision and a rebuild; not part of this container |

**Hypothesis, not a conclusion:** MowgliNext reports stale shared memory with
Fast DDS on ARM, which is why Cyclone is worth trying here. That is a claim from
another project, not a measurement of ours. **Test it before anyone acts on it:**
run the same topic throughput on both RMWs on arm64 and compare, and record the
numbers. Until then the container installs both so the experiment costs nothing,
and no code, launch file or CI setting should assume either one.

## Mixed ROS 1 and ROS 2 graphs — an open question, not a solved one

A ROS 2 node and the ROS 1 simulator are **not on the same graph**: a publisher in
this container is invisible to `rostopic` in `omdev` and vice versa. Nothing in this
repository bridges them, and `ros-jazzy-ros1-bridge` is **not in the Jazzy apt
repository** (checked on the arm64 base image: the only `*bridge*` packages are
`cv_bridge`, `depthai_bridge`, `domain_bridge`). So a milestone that wants to watch a
ROS 2 node drive a ROS 1 sim has to decide something first — build the bridge from
source, run the sim side under ROS 2, or prove each half in its own graph and say so.

That decision belongs to the coordinator, not to whoever is editing a CMakeLists at
11 p.m. If you hit it, report it; do not quietly grow the task.

## Two things the first ported package exposed (both container-level, neither solved here)

### 1. `colcon build` succeeds and the package still is not on `AMENT_PREFIX_PATH`

`source install/setup.bash` after a successful build leaves `AMENT_PREFIX_PATH`
pointing only at `/opt/ros/<distro>`, so `ros2 run <pkg> <exe>` reports
"Package not found". Diagnosis, so the next person does not re-derive it: the
generated `install/<pkg>/share/<pkg>/package.dsv` lists only the colcon hooks
(`cmake_prefix_path`, `pkg_config_path`, `ros_package_path`) and **not** the ament
`local_setup` entry that carries `AMENT_PREFIX_PATH` and `PATH`. A normal ament
package has that line. The difference tracks the manifest: ament's CMake side reads
`package.xml`, and for a dual-build package that is the **catkin** manifest — the
conditional `package_ament_cmake.xml` is only what colcon uses to identify the
package.

Workaround in use by the evidence scripts, and it is a workaround, not a fix:

```bash
source /opt/ros/<distro>/setup.bash                              # the entrypoint already did this one
source /opt/ros2_ws/install/<pkg>/share/<pkg>/local_setup.bash   # ament's own prefix setup
```

The second path is **that overlay's install directory, wherever the invocation wrote it** — `/opt/ros2_ws`
is the path the older evidence runs chose, not a location the image provides. In the short-lived form the
build and the sourcing share one shell, so the path is the one that invocation made.

Options, **not chosen** — this is a plan decision and it will hit every package in
the milestone:

| option | what it means | cost |
|---|---|---|
| keep the conditional manifest + source the package-level setup | nothing in the tree changes; the extra `source` line is permanent | every script and every human has to remember a non-standard line |
| make `package.xml` itself dual-declarative (`<export><build_type>ament_cmake</build_type>`) | one manifest, standard sourcing | needs verification that catkin and colcon's catkin support both ignore what they should; risk of the ROS 1 build silently changing identification |
| ROS 2 packages live in their own overlay tree (`src/ros2/<pkg>`) with normal ament manifests | cleanest build behaviour, no dual manifest | the same source appears twice, or the tree has to move — a packaging decision, not a build flag |
| generate `package.xml` per build system at configure time | one source of truth for metadata | build-time magic; hardest to review |

### 2. Under QEMU arm64, Fast DDS discovery fails between two processes in one container

`ros2 topic pub` sits in "Waiting for at least 1 matching subscription(s)" with a
live listener on the same host, with and without `ROS_LOCALHOST_ONLY`. Cyclone works
when pinned to loopback with multicast off:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'
```

Control experiment (no project code involved): `src/lib/xbot_remote/tools/rmw_discovery_probe.sh`.

Re-checked 2026-12-01 so nobody wastes an hour on the obvious shortcut: setting the
modern `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with **Fast DDS** does **not** fix
it under emulation — the listener still sees nothing and the publisher times out.
Cyclone pinned to loopback is the path that works here, which is why `run.sh` sets
the range (for the LAN hazard) and the evidence scripts still choose Cyclone.

**Scope of that claim: QEMU on an x86 host.** It is not a measurement of ARM
hardware and must not be cited as support for the Cyclone-on-ARM hypothesis. Add to
the Pi checklist: **does Fast DDS discover at all between two local processes on
native arm64**, and only then the throughput comparison above.

## Probes this container is expected to pass

Every line is its own short-lived container — same form as the run section, image by id as an argument.

```bash
docker run --rm --name omdev2-<task>-doctor --platform linux/amd64 "$DEV_IMAGE" bash -lc 'ros2 doctor'
# exit 0 — run 2026-12-06 on this host against the amd64 pin (container omarch-290-doctor). proving line:
# All 5 checks passed
# Note the FORM: `ros2 doctor --report` — the command this page used to print — prints a REPORT and no
# verdict line at all; the verdict comes from `ros2 doctor` without `--report`. That run's report ends at
# `TOPIC LIST / topic : none`, which is a correct answer in an empty graph, not a pass.
# Same run: 28 `has been updated to a new version` UserWarnings and nothing else — a count that moves with
# the apt index, so never read the warning COUNT as the verdict, and never read a truncated tail as the
# whole set (the first draft of this line said 3, because it was written from the last six lines).

docker run --rm --name omdev2-<task>-rmw --platform linux/amd64 \
  -e RMW_IMPLEMENTATION=rmw_cyclonedds_cpp "$DEV_IMAGE" bash -lc 'ros2 doctor --report'
# exit 0 (container omarch-290-rmwimpl). proving line — this is what "the rmw this Dockerfile installs is
# real and selectable" means, and it is the only form that proves it: `ros2 pkg executables
# rmw_cyclonedds_cpp` prints nothing, because the package ships no executable to run.
# middleware name    : rmw_cyclonedds_cpp
# Unset, the same report says `middleware name    : rmw_fastrtps_cpp` — the base default. The image's own
# Config.Env selects no rmw (measured by `docker image inspect`); only the entrypoint's `source` runs.

docker run --rm --name omdev2-<task>-arch --platform linux/amd64 "$DEV_IMAGE" uname -m
# exit 0. proving line on this host: x86_64
# `aarch64` is the answer from arm64 hardware, or from an emulated container — a probe that EXPECTS
# aarch64 on an amd64 host is testing the emulator and reporting it as the image.
```

Transcripts: `team/epic/epic-1-ros2/artifacts/task-290/raw/` (`06-…`, `07-…`, `11-…`).
**Not run by this page's rewrite:** the empty-workspace `colcon build` probe this section used to print.
It is a build, so it belongs to the coordinator's lock and to the root page's build rules
(`TEAM.md` §6.2, [../../../AGENTS.md](../../../AGENTS.md)) rather than to a paste-able probe here.

### One known failure that is the emulator, not the image

Under **QEMU arm64 emulation** (any x86 host), the Lyrical image reports
`1/5 check(s) failed — Failed modules: network`:

```
UserWarning: Unable to access network interface statistics for eth0:
             [Errno 38] Function not implemented (originated from ioctl(SIOCETHTOOL))
```

`ioctl(SIOCETHTOOL)` is simply not implemented by `qemu-aarch64` user-mode emulation.
The same probe on the same host under `--platform linux/amd64` returns
`errno=14 Bad address` — the syscall exists and is dispatched, only my buffer was
wrong. Jazzy's `ros2doctor` hits the same warning and still reports `All 5 checks
passed`; Lyrical's counts it as a failed check. **Closed on native arm64
[owner's Pi run, 2026-12-01]: both images build clean and both report `All 5 checks
passed` there.** So the Lyrical failure was the emulator, exactly as suspected, and
this section stays as the record of how to tell the two apart — not as an open
defect. Do not "fix" it by disabling the check.

**The other side of that record, measured natively:** on this amd64 host, in the amd64 build of this
recipe, `ros2 doctor` exits **0** with `All 5 checks passed` and **no network-check warning in the whole
log** (`…/task-290/raw/07-ros2-doctor-verdict.txt`, 2026-12-06). So the failed `network` check needs the
emulator on both counts — the image and the distro are not the variable.
