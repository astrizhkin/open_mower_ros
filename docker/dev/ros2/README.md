# ROS 2 dev container

Dev-only. Nothing here is installed on a mower, and nothing here is part of the
production image path — that is `docker/Dockerfile.proxy`, built by Gitea Actions,
devops scope. Do not "improve" this file into that path or the reverse.

## Why the distro is a build argument

The owner has not chosen between **Lyrical** and **Jazzy**, and the first ROS 2
milestone must not wait on that choice. So the distro is `ARG ROS2_DISTRO` and
nothing in the tree branches on it. Pick one to develop against today; switching
later is a build argument, not a patch.

Both bases publish `linux/arm64/v8` on Docker Hub, and this container is built and
run on **arm64** on purpose: the Pi runner is the only place the production image
is built, so a dev container that only worked on amd64 would hide arm64 breakage
until it was expensive.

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
  -v $WS/src/open_mower_ros:/opt/open_mower_ros \
  striga-ros2-dev:jazzy infinity

docker exec omdev2 bash -c "source /opt/ros/jazzy/setup.bash && ros2 doctor --report"
```

Never use a bare `docker exec omdev2 <cmd>` for ROS work — no `ROS_*`, no `PATH`,
no `RMW_IMPLEMENTATION`. Source `/opt/ros/<distro>/setup.bash` first, then the
workspace's `install/setup.bash` if one exists.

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
passed`; Lyrical's counts it as a failed check. **Re-run on native arm64 (the Pi
runner) before treating this as an image defect** — and do not "fix" it by disabling
the check.
