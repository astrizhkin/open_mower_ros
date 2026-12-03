# ROS 2 dev container

Dev-only. Nothing here is installed on a mower, and nothing here is part of the
production image path — that is `docker/Dockerfile.proxy`, built by Gitea Actions,
devops scope. Do not "improve" this file into that path or the reverse.

## Which machine the examples below describe

**The build and run examples in this file are `--platform linux/arm64`, and they describe the Pi, not
the team's working host.** The host most of this project is developed on is native **amd64**, and the
image every agent page pins (`sha256:14ec69b28c4e…`) is the **amd64** build of this recipe. The
floating tag `striga-ros2-dev:jazzy` has resolved to the **arm64** build on that host, so pass
`--platform` on every single invocation and say which architecture your result describes. arm64 is
verified by a dispatched Gitea Action run by devops, or on the Pi itself — **never by an emulated
build on the amd64 host**, which is a different measurement wearing the same clothes.

Two consequences for the run section further down: `run.sh` as written starts
`--platform linux/arm64` and bind-mounts the shared checkout read-write, so on the guarded host it is
not runnable as-is (board `task-205` carries the fix); and `docker exec` into a container you did not
start through the guard is denied there — the agent pages drive this image with `docker run --rm` plus
a bind mount instead. The agent page for this directory, [AGENTS.md](AGENTS.md), describes what the
current host actually runs.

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

```bash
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

## Run — same conventions as the ROS 1 dev container

The checkout is bind-mounted at `/opt/open_mower_ros`, exactly like `omdev`, so the
ROS 1 and ROS 2 containers share one tree instead of duplicating it. Started with
`--entrypoint sleep` and driven with `docker exec`, for the same reason: a fresh
checkout has no build output to source.

```bash
export WS=/home/andy/Projects/dsh/dsh-workspace/striga
docker rm -f omdev2 2>/dev/null
docker run -d --name omdev2 --platform linux/arm64 --entrypoint sleep \
  -e ROS_DOMAIN_ID=42 \
  -e ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  -v $WS/src/open_mower_ros:/opt/open_mower_ros \
  striga-ros2-dev:jazzy infinity

docker exec omdev2 bash -c "source /opt/ros/jazzy/setup.bash && ros2 doctor --report"
```

or just `docker/dev/ros2/run.sh`, which sets the same two variables and prints them
so a transcript shows which graph produced a number.

Never use a bare `docker exec omdev2 <cmd>` for ROS work — no `ROS_*`, no `PATH`,
no `RMW_IMPLEMENTATION`. Source `/opt/ros/<distro>/setup.bash` first, then the
workspace's `install/setup.bash` if one exists.

## Discovery: domain, range, and what actually collides

Two settings, both set by `run.sh`:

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

Build ROS 2 packages in their own workspace, or point colcon's outputs elsewhere:

```bash
docker exec omdev2 bash -c "source /opt/ros/jazzy/setup.bash && \
  mkdir -p /opt/ros2_ws && cd /opt/ros2_ws && \
  colcon build --paths /opt/open_mower_ros/src/lib/<pkg>"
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
source /opt/ros/<distro>/setup.bash
source /opt/ros2_ws/install/<pkg>/share/<pkg>/local_setup.bash   # ament's own prefix setup
```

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

```bash
docker exec omdev2 bash -c "source /opt/ros/<distro>/setup.bash && ros2 doctor --report"   # 0 errors
docker exec omdev2 bash -c "source /opt/ros/<distro>/setup.bash && \
  mkdir -p /tmp/empty_ws/src && cd /tmp/empty_ws && colcon build"                          # exit 0
docker exec omdev2 uname -m                                                                # aarch64
```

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
