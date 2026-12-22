# docker/dev/ — agent guide

The development harness of this repository: the **ROS 2 dev image** — its recipe (`Dockerfile`) — and
the **ROS 1 simulation harness** runbook below. The five scripts that used to sit in this directory
(`run.sh`, `sim-up.sh`, `sim-down.sh`, `smoke.sh`, `motion_check.py`) moved to **`tools/`** at the
repository root per a later owner ruling of 2026-12-15 (board task-142); `mosquitto.dev.conf` stayed
here, and `sim-up.sh` still binds it from here. Per the owner ruling of 2026-12-15 (board task-141)
the human-facing document and the agent document are **one page**: the human sections sit on top, the
verified agent commands below. The `README.md` beside this page is a two-line pointer to it, not a
second page.

**Dev-only. Nothing here is installed on a mower, and nothing here is part of the production image
path.** Nothing in this directory is referenced by `Dockerfile`, `Dockerfile.omdebug`,
`Dockerfile.incremental` or `Dockerfile.proxy`; the production path is `docker/Dockerfile.proxy`,
built by Gitea Actions, devops scope (rule 16). Do not "improve" this directory into that path or
the reverse.

**Every verified command on the ROS 2 half of this page is amd64 unless it says otherwise.**
Day-to-day work on this host is native x86_64; **arm64 is verified by a dispatched Gitea Action run
by devops, or on hardware — never by an emulated build here.** The examples that carry
`--platform linux/arm64` describe the Pi, not the team's working host — see "Which machine the
examples below describe".

## Two harnesses, one graph line

The ROS 1 sim harness and the ROS 2 dev image share a directory, not a graph. **`ros2` is not
involved in the ROS 1 harness:** that harness is the ROS 1 simulation inside the ROS 1 graph. ROS 1
and ROS 2 are separate graphs and no message crosses between them (plan §2e). What the ROS 2 side
can and cannot see of the ROS 1 side — and the open bridge decision — is under "Mixed ROS 1 and ROS
2 graphs" below.

## Paths: what the shell sees is not always what the daemon sees

Plain `docker`, no compose. Run from anywhere; the workspace root is `$WS` if you set
it, otherwise it is derived from the script's own location in `tools/`.

**If you are running from inside another container or an agent sandbox**, the path
this shell sees is not always the path the Docker daemon sees, and the daemon
validates bind sources against *its* filesystem. `sim-up.sh` probes that first and
tells you; the fix is to pass the daemon's path:

```bash
WS=/path/the/daemon/sees bash src/open_mower_ros/tools/sim-up.sh
```

**How to find that path:** run it once **without** `WS`. The guard denies the bind and
the denial names the **allowed root** — not the workspace path. Append `/striga` to the
root it prints. Worked example, from this host's actual denial
`outside allowed roots [/home/andy/Projects/dsh/dsh-workspace]`:

```bash
WS=/home/andy/Projects/dsh/dsh-workspace/striga bash src/open_mower_ros/tools/sim-up.sh
```

(`docker inspect` on another container is not an option here: the guard denies it, so the
denial is the only instrument.)

## The ROS 1 sim harness — build, start the simulation, prove it moves

**Dated note, 2026-12-15 (board task-142): paths moved.** The scripts of this harness (`sim-up.sh`,
`sim-down.sh`, `smoke.sh`, `motion_check.py`) now live in [`../../tools/`](../../tools/) at the
repository root; `mosquitto.dev.conf` stayed in this directory and `sim-up.sh` binds it from there.
The command examples below carry the **live** paths. The observation table, the run narratives and
the era prose quote the harness by file **name** and keep their original wording — historical
records keep their wording, live instructions follow the move.

### Prerequisites (all three must already be true)

```bash
docker images | grep striga-omdebug          # the dev image (TEAM.md §2.1)
test -f striga-container/striga.env && echo env-ok      # the owner's env file
test -f src/open_mower_ros/devel/setup.bash && echo built-ok   # TEAM.md §2.2
```

If the third is missing, build once (about 10 minutes cold):

```bash
docker run --rm --entrypoint bash striga-omdebug -c 'echo use the build loop in TEAM.md 2.2'
```

The build loop is a container with the checkout mounted; see **TEAM.md §2.2** — do not
improvise a second recipe here.

### Start

```bash
bash src/open_mower_ros/tools/sim-up.sh
```

Creates the `omqa-*` network and broker (eclipse-mosquitto:2 with
`mosquitto.dev.conf`), then **creates** the sim container, copies the map fixture and
`botctrl.py` into it while it is still stopped, and starts it. **`roslaunch` is the
container's main process (PID 1)** — `docker` owns its lifetime and `docker rm -f` is
the shutdown. It used to be started with `docker exec -d`, which made the harness
depend on a detached exec surviving; on this host it does not. Nothing here defeats a
teardown: the stack simply is not started through the exec channel any more.

Names come from one prefix (`OMQA_PREFIX`, default `omqa`), so two runs with different
prefixes do not share — and tear down — the same broker and network.

`--gui` is accepted but refuses with exit 2: rviz needs an X11 bind and host
networking, both denied by the Docker guard in this workspace (TEAM.md §1.2).

### Prove it moves

```bash
bash src/open_mower_ros/tools/smoke.sh
```

Readiness gate → `botctrl status --once` → one `start-mowing` → 60 s motion check on
`/cmd_vel` (judged) and `/joy_vel` (reported). Exit 0 = green. It calls `sim-up.sh`
itself if nothing is running, so this one command is the whole test.

`/cmd_vel` is judged on **two** properties: a sample-count floor **and** a minimum
peak speed (`CMD_VEL_FLOOR=10`, `CMD_VEL_PEAK=0.05`). The peak is what makes the
measurement mean something — a bare count is met by ten zero Twists from a mower that
was never asked to move. The measurement runs in its own container sharing the stack's
network namespace (`docker run --network container:omqa-dev`), so its lifetime belongs
to `docker run` and not to an exec stream.

| exit | meaning |
|---|---|
| 0 | green — every judged reading met its own expectation |
| 1 | not green — a measurement failed, or the stack crashed with an error it named itself |
| 2 | bad usage (`--gui`, unknown argument). **Also** what a bash syntax error returns: bash parses a script as it reads it, so a broken edit can surface minutes into a run with this code — run8's exit 2 was exactly that, not a `--gui` request |
| 3 | **not a clean run** — a precondition of the test itself failed: the stack was already `MOWING`, or a required input is missing (`striga.env`, `devel/setup.bash`, the map fixture, `botctrl.py`). Nothing was measured in any of those cases, so they are not 1 |
| 4 | **environment** — the question could not be asked: the container was unreachable, the measurement container could not start, the ROS master was unreachable. No measurement, so no verdict about the product |

A red with exit 3 or 4 is not a product failure. Read the line above it.

**Reads are retried; the write is not.** Every `docker exec` goes through a helper that
appends a sentinel inside the container — `( <command> ); echo __DX_RC=$?` — because
`docker exec` propagates the *remote* command's exit code, so a container that was
reached and answered "no" looks exactly like a transport failure if you read the status
alone. The sentinel's **presence** is the proof the transport worked; its absence is the
only transport failure. That distinction is what lets a delivered-but-refused mowing
command be exit 1 instead of exit 4 — and it is why `start-mowing` is **sent once**:
retrying a read is safe, retrying a write is a decision, and while the ambiguity existed
a refused command would have been sent four times.

**What has actually been observed, and when.** Each row is a specific run on this
host (x86 + qemu-aarch64, Docker guard), with the commit the page and scripts were at.
If a row does not match what you are seeing, the host changed — not the page.

| leg | observed | at |
|---|---|---|
| `sim-up.sh` bring-up (broker, container created + seeded + started, botctrl copy) | green, runs 17–19 | 2026-12-01, `8b63651`–`af71b74` |
| readiness gate (3 nodes + a publisher on `/mower/status`) | green at **+35 s** (runs 16–18) and at **+2 s** in runs 19–20 — **but the +2 s is not a cold measurement**: `sim-up.sh` had already given the stack ~79 s of head start before the gate began (QA recorded this against run19/20, and it applies to my own transcripts too). What run12 actually established is narrower than the sentence I wrote there: at a 300 s budget the stack was **not ready at 308 s**, and 15 nodes with a publisher were present when I checked by hand about five minutes later. **"About five minutes under qemu" is therefore an inference from one run, not a measured cold-start figure — and QA's run neither confirmed nor contradicted it.** The budget is 600 because 300 was observed to be too small, not because 600 is the right estimate. | 2026-12-01, `0e563f3` / `af71b74`; correction from QA's cold run at `a23ba1d` |
| `botctrl status --once`, state check, `start-mowing` | green in run19: `IDLE` → published `mower_logic:idle/start_mowing` → state after `MOWING / mow-0`, pose `(0.00,3.00)` → `(-3.72,11.44)` | 2026-12-01, `af71b74` |
| `/cmd_vel` measurement | **green in run19: 1197 samples, peak 0.600, PASS** over the 60 s window. `/joy_vel`: 0 samples, reported not judged — nothing publishes it with `OM_TELEOP_ENABLED=False` | 2026-12-01, `af71b74` |
| **`SMOKE OK`** | **run19, 103 s, exit 0** — the first one anywhere. Runs 1–18 produced only 1s, 2s, 3s and 4s. **Re-verified as run20 after the sentinel, label-scoped teardown, publishers-only gate and send-once changes: 71 s, exit 0, `/cmd_vel` 1200 samples peak 0.600 PASS, after-state `MOWING / mow-0` pose `(-3.73,11.43)`** | 2026-12-01, `af71b74` then `df9df42`–`d1c33b6` |
| exit 3 (not a clean run) | run16: the stack was genuinely `MOWING` from a previous run; the state was observed, not assumed | 2026-12-01, `0e563f3` |
| exit 4 (environment) | run17: the measurement tool could not reach the master, printed `motion: NOT MEASURED`, and the harness propagated 4 instead of inventing a verdict | 2026-12-01, `0e563f3` |

**How the green was earned, because it is the useful part.** Four separate failures
stood between the harness and a real measurement, and each was a number standing in
for an answer that had not been given: an unbounded `rosnode list` that hung the gate
silently (run13); a guard stream reset that returned rc 0 with an empty body, parsed
as "zero nodes" (run14); the probe container inheriting the image's mower entrypoint,
whose exit 1 was taken as the measurement's verdict (run15); and `rospy.Subscriber`
without `init_node`, which registers nothing and reports a clean `samples=0` for a
topic publishing at 20 Hz (run18, reproduced by hand while `rostopic hz` in the same
container counted every message). None of these were visible from reading the code.

**Timing, measured:** the green run's smoke phase was **103 s**; a run where the
measurement fails is ~170 s; QA's cold run with the old 600 s budget was **666 s**,
over the 10-minute cap in TEAM.md §4.5 — that cap is exceeded by a cold start on this
host, which is a host fact to report, not a number to shrink until the test fits. The
brief's "under two minutes" does not hold under QEMU emulation; on native arm64 the
same scripts should be far quicker, and that has not been measured here.

**Re-running smoke.sh needs a fresh stack.** `mower_logic` dispatches an action to the
*current* behaviour, so a stack left `MOWING` by the previous run cannot exercise the
mowing command at all. `smoke.sh` checks the state first and exits **3** with
"NOT A CLEAN RUN" rather than waiting for a state that will never arrive:

```bash
bash src/open_mower_ros/tools/sim-down.sh
bash src/open_mower_ros/tools/sim-up.sh
bash src/open_mower_ros/tools/smoke.sh
```

### Teardown (part of the test, not an afterthought)

```bash
bash src/open_mower_ros/tools/sim-down.sh
```

Removes everything **labelled** `omqa.prefix=$PREFIX` — the sim container, the broker,
the measurement probe — plus the `omqa-*` network, and prints what is left:
harness-owned containers (must be none), other containers on the host (not ours, not
touched), the two host directories that must be unchanged, and any `.bag` anywhere
under the workspace.

**It can fail, and that is the point:** exit **1** when a harness-owned container or
network remains, so rule 15 can be gated on it rather than read off a print. The
scope is a **label**, not a name — a run started with `SIM_NAME=…` or `OMQA_PREFIX=…`
is still found, removed and reported, which a name-prefix check would have missed.

It does **not** delete host bags — the owner's `ros_home/` legitimately holds
`autoload.bag` and `checkpoint.bag`, and a harness that deletes files it did not
create is not a harness. Run19's widened search found seven more host bags outside
`striga-container/` that the old scope never reported; they are listed for a human.

### botctrl on its own

`botctrl` is the product's MQTT door — the same one the app uses. It lives in
**`striga_cli/ros/botctrl.py`**, not in this repo; `sim-up.sh` copies it to
`/tmp/botctrl.py` inside the container.

```bash
docker exec omqa-dev python3 /tmp/botctrl.py status --once
docker exec omqa-dev python3 /tmp/botctrl.py start-mowing
docker exec omqa-dev python3 /tmp/botctrl.py pose --duration 60 --csv /tmp/pose.csv
docker exec omqa-broker mosquitto_sub -h localhost -t 'robot_state/#' -W 5   # broker side
```

**Use the wildcard.** The product never publishes a bare `robot_state` topic —
`try_publish_all()` in `src/lib/xbot_monitoring/src/xbot_monitoring.cpp:120-128` writes
`robot_state/json` (only when `OM_MQTT_PUBLISH_JSON` is on) and `robot_state/bson`. I
read that from the source; QA measured the consequence on a cold run at `a23ba1d`:
`-t 'robot_state'` returned **0 bytes, exit 27** seconds after a green smoke run, while
`-t 'robot_state/#'` on the same broker at the same moment returned both streams. A cold
reader holding only the first line would honestly conclude "the broker is silent", which
is false.

**`-W` is not a pass/fail signal.** `mosquitto_sub -W N` exits non-zero when the wait
expires, so a non-zero status here means "no message in the window", not "the product is
broken" — and with the wrong filter it always means that.

### What is a measurement and what is a sim constant

| reading | status |
|---|---|
| `/cmd_vel` sample count and peak | **measured on the wire** — this is the proof the command reached the behaviour |
| `/joy_vel` | **measured, but silent by design** — `OM_TELEOP_ENABLED=False`, so nothing publishes it; reported, never judged |
| pose / position deltas | **sim dead reckoning** — GPS is not published in simulation, so drift is expected and is a finding, not a bug |
| `sensors/om_battery_soc` 95, `om_v_battery` 39, `om_battery_temperature` 20, `om_*_esc_temp` 45, `om_mow_motor_temp` 40 | **sim constants** — the simulator reports them; they are not measurements of anything on your machine. `battery_soc = 95` is literally assigned in `src/mower_simulation/src/mower_comms_sim.cpp:211`. Paste `45` into an acceptance page as a temperature and you have written a fiction |
| `sensors/om_mow_motor_rpm` **0**, `om_mow_motor_current` **0**, `om_gps_accuracy` **999**, `om_v_charge` 0, `om_battery_current` 0 | **sim constants that read like measurements** — a zero with a plausible name. `om_mow_motor_rpm` is `mow_esc_status.rpm`, which the sim never fills (`src/mower_logic/src/monitoring/monitoring.cpp:96`); `om_gps_accuracy` is declared with no value source at all (`monitoring.cpp:97`), so `999` means "no GPS in simulation", not a bad fix |
| `sensors/om_height`, `om_surface_angle` | **vary, but derived** — they come from the sim's own pose, so they move when the model moves and prove nothing about terrain |
| blade / mowing behaviour | **not modelled** — `OM_ENABLE_MOWER=False`; a run that "proves the blade" is proving nothing |
| map used | the owner's `striga-container/ros_home/map.geojson`, **copied** into the container's `/tmp/ros` |

### Things that will bite

Each bullet below was hit on this host while building the harness, and the run that
hit it is named in the observation table above or in `team/acceptance/T1.3/`.

- **`--env-file` does not strip quotes.** `striga.env` carries `OM_BODY="STRIGA"` and
  the container receives the literal `"STRIGA"`, which aborts roslaunch on a missing
  hardware yaml. `sim-up.sh` re-declares the affected variables with `-e` after
  `--env-file`. **Never edit the owner's env file to fix this.**
- **`ROS_HOME=/tmp/ros` with nothing bind-mounted there.** roslaunch's node cwd is
  `ROS_HOME`, and `mower_map_service` / `MowingBehavior` write there. A previous run
  that bind-mounted the owner's `ros_home` overwrote their `autoload.bag`,
  `autoload.geojson` and `checkpoint.bag`.
- **`mower_params/` is mounted `:ro`, and must stay that way.** Until task-247 this
  harness mounted the owner's parameter directory **read-write** — a ROS 1-era line,
  and the only harness path anywhere in `docker/` that could change the deployed
  parameter files under us. Nothing in the stack writes there: every consumer of
  `PARAMS_PATH` is a reader (`rosparam command="load"` / `--params-file`), and a
  harness that could write those files would be both suspect and witness. If a future
  run needs to change a parameter, it copies the file inside
  the container and edits the copy; it does not re-open this mount for writing.
- **The map fixture must be seeded.** `mower_map_service` resolves the map filename
  against the node cwd; with no `map.geojson` in `/tmp/ros` the run fails as a
  mowing-path failure when it is really a harness gap.
- **`OM_MQTT_PORT` is overridden to 1883.** The owner's env file says `11883`, which
  nothing listens on in this topology (TEAM.md §4.4 calls it a standing oddity; it is
  reported, not fixed).
- **`docker exec` through the guard occasionally resets its socket.** `smoke.sh`
  retries four times and prints each failure. A red run that prints retry lines is a
  harness artifact, not a product failure — check before filing it.
- **Nothing long-running is started through `docker exec` any more, on purpose.**
  Earlier versions started roslaunch, and the measurement, with `docker exec -d`; on
  this host the guard tears those processes down, and the harness kept reporting
  numbers for work that had not happened. The fix was structural, not a workaround:
  the stack is the container's main process and the measurement is its own container,
  so `docker` owns both lifetimes. There is deliberately **no** mechanism here to make
  a process outlive the exec channel — a harness that only produces numbers because a
  process slipped past a teardown the environment imposed has put that environment in
  its dependency graph. What remains on the exec channel is short calls only
  (`rosnode list`, `rostopic info`, `botctrl status`), each bounded by `timeout`
  inside the container, because an unbounded one can hang the harness with no output
  at all.

## The ROS 2 dev image — what it is, and why the distro is a build argument

### Which machine the examples below describe

**The examples in this page that carry `--platform linux/arm64` describe the Pi, not the team's working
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

Both bases publish `linux/arm64/v8` on Docker Hub, and **on the Pi** this container is built and
run on **arm64** on purpose: the Pi runner is the only place the production image is built, so a
dev container that only worked on amd64 would hide arm64 breakage until it was expensive. On the
amd64 host the same recipe is built for `linux/amd64` — see above.

### The distro is a build argument — and the current default is Jazzy

**Decision, 2026-12-01 (owner, from the Pi run): `ROS2_DISTRO=jazzy` is the default.
This supersedes the 2026-11-30 preference for Lyrical.** It is still a build
argument and nothing in the tree branches on it — that is what makes "for now"
safe.

Why it flipped, measured on native arm64 rather than inferred:

- **Both** images build clean on the Pi and **both** report `ros2 doctor`
  "All 5 checks passed". The Lyrical `network` failure the team had been carrying
  was a QEMU artifact, not a property of the distro (see the emulator section at the
  bottom of this section).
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

### Build — the context is this directory, not the repository root

The image copies nothing in — the checkout is bind-mounted at run time — and the tree carries
~200 MB of `build/`+`devel/` with no `.dockerignore` to exclude it, so a
repo-root context would upload all of that for nothing.

`DOCKER_BUILDKIT=0` is required on this host, for the same reason the ROS 1 dev
image build uses it: BuildKit wants to start a `buildx_buildkit_default`
container, and the container guard refuses anything it did not create.

**The build command for this host is the verified block in "The image build" below** —
amd64, `DOCKER_BUILDKIT=0`, with its exit code and proving line — and a rebuild is the coordinator's
batched decision, not a step a task takes for itself. The pair below is the **Pi's arm64 build**, kept
because the distro decision above was made there:

```bash
# THE PI. Do not run these on the amd64 host: an emulated arm64 build is banned for day-to-day work
# (TEAM.md §4.5), and `-t striga-ros2-dev:jazzy` writes the tag that an amd64 session then resolves to an
# arm64 image — see "Which machine the examples below describe". If this pair is run anywhere, it is run
# on the Pi and its output is arm64 evidence only.
DOCKER_BUILDKIT=0 docker build --platform linux/arm64 \
  --build-arg ROS2_DISTRO=jazzy \
  -t striga-ros2-dev:jazzy docker/dev

DOCKER_BUILDKIT=0 docker build --platform linux/arm64 \
  --build-arg ROS2_DISTRO=lyrical \
  -t striga-ros2-dev:lyrical docker/dev
```

What you get on top of `ros:<distro>-ros-base`: `colcon` +
`colcon-common-extensions` (stated explicitly rather than inherited), `ros2doctor`,
`rmw-cyclonedds-cpp`, `git`, and an updated `rosdep` index. Nothing is built into
the image and nothing from the checkout is copied in.

### Run — the container form belongs to [`../AGENTS.md`](../AGENTS.md)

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
repository-root page, [../../AGENTS.md](../../AGENTS.md); the probe above is what this page actually
executed. `/ws` is where every command on this branch expects to stand; the old block used the ROS 1
container's `/opt/open_mower_ros`, and a page that mounts one path while its commands assume another is
how a `127` gets read as a code failure.

**Environment, so nobody re-adds a `source` line that is already done for them:** the image's entrypoint
is `source "/opt/ros/$ROS_DISTRO/setup.bash" --` then `exec "$@"` (measured by reading `/ros_entrypoint.sh`
in the pinned image, `…/task-290/raw/14-image-entrypoint.txt`), so a short-lived run starts with the distro
environment in place and needs only `install/setup.bash` on top, in the same invocation. Override the
entrypoint and every later step has to source the environment itself — that rule and its exit-code shapes
are owned by `docker/AGENTS.md`.

### The dev container — `run.sh`, named, and **not runnable on this host**

The script lives in [`../../tools/run.sh`](../../tools/run.sh) since the 2026-12-15 move; the page and
its rationale stay here.

```bash
bash tools/run.sh jazzy              # NOT runnable as it stands — the shape to run is the probe block above
```

**No exit code and no proving line, because running it as it stands breaks rules on this host** (board
`task-205` carries the fix). Four of its lines are the reason: a `docker rm -f omdev2` that clears a
container by a **shared** name another session may own; `--platform linux/arm64` on an amd64 host; a
bind-mount of the **shared** checkout read-write into a container running as root, which leaves root-owned
artefacts in a tree someone else is building in; and a final `docker exec`.

**The exec half, measured 2026-12-06, because whoever fixes the script needs the wording right:** a
container this session did **not** start through the guard is refused by name —
`docker-guard: container omdebug was not created through this guard`, exit **1** — while for a long-lived
container this session **had** started through the guard, the first `docker exec` exited **1** with
`read unix @->/run/guard/guard.sock: read: connection reset by peer` and the retry on the same container
answered `x86_64` (`team/epic/epic-1-ros2/artifacts/task-290/raw/02-…`, `03-…`, `05-exec-attempt-1.txt`,
`05-exec-attempt-2.txt`). So "the guard denies `docker exec`" is exact for someone else's container and
only intermittently true for your own. Either way, a script whose last step is an exec ends on a step that
can fail for a reason outside the script; the shape with no such step is the probe block above, and that
shape — `docker run --rm --platform linux/amd64`, own worktree mounted, image by id as an argument — is
what this session's probes were run with (`…/task-290/raw/06-…`, `07-…`, `11-…`, all exit 0). **This page
does not print the long-lived shape at all**, so do not go looking for a green to compare against; run the
probe block and take your own exit code.

What the script *is for* survives all of this, and it is the one thing worth copying: it sets
`ROS_DOMAIN_ID` and `ROS_AUTOMATIC_DISCOVERY_RANGE` and **prints them**, because a graph that shares a
DDS domain with someone else's looks exactly like one that does not. Until the task-205 fix lands, copy
the `-e` settings, not the script.

### Discovery: domain, range, and what actually collides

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

### The trap to know before the first build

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
# ../../AGENTS.md). What this block demonstrates is the mount discipline, which is this page's.
docker run --rm --name omdev2-<task>-stage --platform linux/amd64 \
  -v "$WS/wt-<id>":/ws:ro \
  "$DEV_IMAGE" bash -lc 'mkdir -p /tmp/ros2_ws && cd /tmp/ros2_ws && \
    colcon build --paths /ws/src/lib/<pkg>'
```

A ROS 1 tree and a ROS 2 tree are not one build. The milestone ports package by
package; a package that has been ported builds under colcon, the rest under catkin,
and each keeps its own output directories.

### RMW options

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

### Mixed ROS 1 and ROS 2 graphs — an open question, not a solved one

A ROS 2 node and the ROS 1 simulator are **not on the same graph**: a publisher in
this container is invisible to `rostopic` in `omdev` and vice versa. Nothing in this
repository bridges them, and `ros-jazzy-ros1-bridge` is **not in the Jazzy apt
repository** (checked on the arm64 base image: the only `*bridge*` packages are
`cv_bridge`, `depthai_bridge`, `domain_bridge`). So a milestone that wants to watch a
ROS 2 node drive a ROS 1 sim has to decide something first — build the bridge from
source, run the sim side under ROS 2, or prove each half in its own graph and say so.

That decision belongs to the coordinator, not to whoever is editing a CMakeLists at
11 p.m. If you hit it, report it; do not quietly grow the task.

### Two things the first ported package exposed (both container-level, neither solved here)

#### 1. `colcon build` succeeds and the package still is not on `AMENT_PREFIX_PATH`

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

Workaround the evidence scripts were using when this section was written, and it was a workaround, not
a fix (dated: those scripts left the repository on 2026-12-17, board task-145; the condition that
needed it ended when `src/lib/xbot_remote/package.xml` declared `<build_type>ament_cmake</build_type>`,
and nothing in the tree runs these lines today):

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

#### 2. Under QEMU arm64, Fast DDS discovery fails between two processes in one container

`ros2 topic pub` sits in "Waiting for at least 1 matching subscription(s)" with a
live listener on the same host, with and without `ROS_LOCALHOST_ONLY`. Cyclone works
when pinned to loopback with multicast off:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
export CYCLONEDDS_URI='<CycloneDDS><Domain><General><Interfaces><NetworkInterface address="127.0.0.1"/></Interfaces><AllowMulticast>false</AllowMulticast></General></Domain></CycloneDDS>'
```

The control experiment for this (no project code involved) was
`src/lib/xbot_remote/tools/rmw_discovery_probe.sh`
— that file left the repository on 2026-12-17 (owner ruling, board task-145: "delete all four");
revival `git show a85d84c:src/lib/xbot_remote/tools/rmw_discovery_probe.sh`. It was a control
experiment, never a shipped tool, so the finding recorded below stands on its own transcripts.

Re-checked 2026-12-01 so nobody wastes an hour on the obvious shortcut: setting the
modern `ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST` with **Fast DDS** does **not** fix
it under emulation — the listener still sees nothing and the publisher times out.
Cyclone pinned to loopback is the path that works here, which is why `run.sh` sets
the range (for the LAN hazard); the evidence scripts chose Cyclone as well in the era this section was
written (they left the repository 2026-12-17, board task-145 — the observation itself is unchanged).

**Scope of that claim: QEMU on an x86 host.** It is not a measurement of ARM
hardware and must not be cited as support for the Cyclone-on-ARM hypothesis. Add to
the Pi checklist: **does Fast DDS discover at all between two local processes on
native arm64**, and only then the throughput comparison above.

### Probes this container is expected to pass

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
(`TEAM.md` §6.2, [../../AGENTS.md](../../AGENTS.md)) rather than to a paste-able probe here.

#### One known failure that is the emulator, not the image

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

## The image build — verified commands (amd64)

```bash
# run this one from the REPOSITORY ROOT, not from this directory:
DOCKER_BUILDKIT=0 docker build --platform linux/amd64 --build-arg ROS2_DISTRO=jazzy \
  -t <local-tag> docker/dev
# the context is this directory, named from the repository root. Standing in this directory the same
# build is `docker build … .` — but the command above is written the way every other command on this
# branch is written, from the root, so the two do not disagree about where you are standing.
# exit 0. proving line, copied from the transcript (measured 2026-12-06, image a41bcaf095f5…):
# Successfully built a41bcaf095f5
# transcript: team/epic/epic-1-ros2/artifacts/task-284/raw/10-image-build-284-devops-2026-12-06.log
# the tag `striga-ros2-dev:jazzy-amd64` moved onto that id on 2026-12-06; the id it pointed at
# (9d7b0eeb20d8…) is still present, untagged, and is the image several earlier claims were made
# in. Every pin field — id, recipe blob and content hash, size, deb count, fingerprint — is in
# team/epic/epic-1-ros2/artifacts/image-pins.md. **Pin by id** (the tag traps are in
# "Which machine the examples below describe" above).
```

**`DOCKER_BUILDKIT=0` is not a preference:** the guard denies BuildKit's container driver.
**`--platform linux/amd64` is not a preference either:** this host also holds an arm64 image under a
sibling tag, and the base image is multi-arch, so an unqualified build resolves an architecture
nobody chose. **Nothing built here says anything about arm64** — the arm64 apt index has never been
checked for the packages this recipe declares.

**A rebuild confirms the package set the *current* index offers, not the set a previously pinned
image carries.** The candidate strings in the recipe's comments are dated for exactly that reason:
pin an image by id, and re-read the candidates before quoting a version.

**Cost, measured:** every declared name installs in one `RUN` line, so **any edit to the install step
re-creates the whole apt layer**. **A build that fails on disk looks exactly like a build that fails on
the recipe — check free space before believing either.** Per-pin image sizes and the layer arithmetic
are recorded with the pins in `team/epic/epic-1-ros2/artifacts/image-pins.md`. *(Host free space is not
quoted here on purpose: it is not a property of this repository, and a number copied into a page goes
false the same hour it is written.)*

## Building the workspace in this image — the Slic3r stage

The image builds nothing itself: the checkout is bind-mounted and the build runs in the container. One step of
that build belongs to **this** page rather than to the package, because it is a property of the
environment and of the image, not of the code being compiled:

```bash
git submodule update --init src/lib/Slic3r    # on the HOST, before the container starts — see below
# then, in the container at the repository root:
cd /ws
colcon build --merge-install
# (Dated: until 2026-12-23, board task-153, this block carried one more line after the cd —
#  `touch src/lib/Slic3r/COLCON_IGNORE` — because the fork's catkin manifest then needed hiding
#  from colcon. The transcript quoted below was produced with that era command, and its counts
#  predate later ports anyway; re-run the block in your own tree for your own count.)
# exit 0. proving line, copied from the transcript (measured 2026-12-06, COLD build, image a41bcaf095f5…):
# Summary: 17 packages finished [6min 50s]
#   3 packages had stderr output: mower_logic slic3r_wrapper xbot_monitoring
# transcript: team/epic/epic-1-ros2/artifacts/task-284/raw/16-cold-build-green-page-command-new-pin-284-devops-2026-12-06.log
# the same command, cold, in the image this one replaced (9d7b0eeb20d8…) is RED on the same tree — see the
# next section — and the branch-verification runner over a tree on this line passes end to end (one current
# result: 2026-12-09, COLD, dev image sha256:083bd87e1a35…, chain now 12 steps):
# `BRANCH CHECK PASSED: 12 steps, every one exit 0.`
# (team/epic/epic-1-ros2/acceptance/T66/raw/06-branch-check-cold-tip-29e98cdb-t66-dev-2026-12-09.log;
#  the superseded 2026-12-06 11-step run stays at team/epic/epic-1-ros2/artifacts/task-284/raw/13-…)
```

**Why the marker is gone, and the error it prevented (dated).** Until 2026-12-23 (board task-153) the
vendored fork carried its own ROS 1 wrapper at `src/lib/Slic3r/package.xml`, **also named
`slic3r_wrapper`** — the same name as this repository's ament wrapper at `src/lib/slic3r_wrapper`.
With the submodule populated and no marker, `colcon list` reported
that one name twice — once for the fork's catkin package under `src/lib/Slic3r`, once for the ament wrapper
under `src/lib/slic3r_wrapper` — and the build died with something that reads like a manifest bug rather than
like a build-system choice. The failure, byte-exact from the transcript:

```
[0.298s] ERROR:colcon:colcon build: Duplicate package names not supported:
- slic3r_wrapper:
  - src/lib/Slic3r
  - src/lib/slic3r_wrapper
```

colcon stamps its own elapsed time on the first line — `[0.298s]` in that run, not part of the message; the
three path lines carry no stamp.

A `COLCON_IGNORE` inside a submodule belongs to the fork, so it **cannot be versioned
from this repository** — that is why the era's marker was a build-time step. What changed on
2026-12-23: the pin moved to the fork's `ros2` branch, where the fork's packaging **is** the ament
package this build wants, and the duplicate workspace-side copy was deleted, so no marker is needed
anywhere and the runner's gitlink step touches nothing inside the submodule. Two era statements, now
historical: a tree-clean proof used to **expect** one dirty ` M src/lib/Slic3r` line once the runner
had run (the marker, not an edit — that line is gone with the marker), and the runner's step 6 used
to create it as part of the population precondition (task-273); step 6 now prints DECLARED + BUILT
and marks nothing in this tree. The standalone ignore generator this page used to point at is
gone — retired 2026-12-15 by owner ruling (board task-139) — and it never wrote inside a submodule
anyway; the `docker/Dockerfile*` recipes build the pin in their own `slic3r` stage and delete the
path before their main build.

**The submodule is fetched, not copied.** `git submodule update --init src/lib/Slic3r` runs on the host: a
container bind-mounting a *worktree* cannot run submodule steps (the tree's `.git` entry is a pointer to a host
path), and the fetch needs the forge. The gitlink is `508352aeeff683514aa5c74f713804ec046cb176` on the fork's
**`ros2`** branch — the branch `.gitmodules` names since 2026-12-23 (board task-153), where the fork carries
its own ament packaging; the fork's `master` still sits at the old catkin-era commit
`48ab075c4c114e07aa935880bcb8f5732cdb37c6`. A fresh anonymous-HTTPS clone fetches all the fork's refs, so
it reproduces the pin either way.

**What the image must carry for this stage to work.** The fork's own build file calls
`find_package(Boost REQUIRED COMPONENTS system thread filesystem)` (`src/lib/Slic3r/src/CMakeLists.txt`, the
line after `set(Boost_NO_BOOST_CMAKE ON)`), and `libslic3r` really uses `boost::filesystem`. The declared Boost
set in the recipe above is what satisfies it. Without `libboost-filesystem-dev` the stage dies at this line —
byte-exact from the transcript, two leading spaces and the version clause included:

```
  Could NOT find Boost (missing: filesystem) (found version "1.83.0")
```

**at find/link, not at compile**: the header arrives from `libboost1.83-dev`, which the other Boost lines pull,
which is why the error names a component and not a file. Measured both ways on 2026-12-05 in the same clean
tree, **with two different commands, and the difference is stated rather than smoothed over**: the green run is
the command above — every package, `colcon build --merge-install`; the red run selects the failing package,
`colcon build --merge-install --packages-select slic3r_wrapper`, because the failure is at configure and the
other eleven packages would only delay reaching it. **Both command lines are written out in their own
transcripts** — green `team/epic/epic-1-ros2/artifacts/task-271/raw/08-cold-build-clean-tree-new-image-271-devops-2026-12-05.log`,
red `…/raw/16-negative-control-command-logged-271b-devops-2026-12-05.log`. The first red run
(`…/raw/09-negative-control-cold-stage-in-previous-image-271-devops-2026-12-05.log`) recorded the outcome but
**not** the command, which is why the red line was re-run: **a control whose command is not recorded is not a
control anyone else can reproduce.**

**The fork's own application is excluded, not repaired.** `src/lib/Slic3r/src/slic3r.cpp` does not compile
against g++ 13 (it uses `std::ifstream` without including `<fstream>`); the fork's ROOT CMakeLists adds
that subdirectory with `EXCLUDE_FROM_ALL` — packaging carried into the fork by the 2026-12-23 port commit
(`508352ae`), where the deleted workspace wrapper's shape used to live — so the target is configured and
never compiled. Nothing inside `src/lib/Slic3r` is edited from this repository, and the fork's former
catkin wrapper is gone — that same commit turned the fork's root wrapper into the ament manifest this
build consumes; this branch has one build system.

## What this page does cover, read-only

The recipe in this directory and the image it produced are checked against each other by the instrument
owned by [../../tools/AGENTS.md](../../tools/AGENTS.md), in the container's own mode — the form the
branch-verification runner uses, which prints an architecture and a fingerprint of the installed set
because a container cannot read its own image id. **One current result, and it is the one that matches
this page's tree.** Measured 2026-12-06 at the SHA in the footer, in image
`sha256:a41bcaf095f5ebf4c576500c37d2a44a4c77a59c331db1c4c66a4a4a70cfa5fd`, exit 0, copied from the run:

```
   installed-set fingerprint: sha256:cfeb4d93b13b211d2a23e22a4e3114cafd017731b4924f69d56bd931306524fa
   ASSERTED  every declared package is installed in the image: 30 of 30 found, 0 missing
   counts — recipe: 30 declared | image: 1095 installed | missing: 0 | undeclared: 1065
```

transcript: `team/epic/epic-1-ros2/artifacts/task-284/raw/12-recipe-check-self-mode-new-pin-a41bcaf095f5-284-devops-2026-12-06.log`,
re-run to the same verdict against the comment-corrected tip in
`…/task-284/raw/15-recipe-comment-correction-284-devops-2026-12-06.log`.
**The same recipe, run in self mode inside the image this one replaced (`9d7b0eeb20d8…`), exits 1** — the two
lines that make the green above a gate, byte-exact from
`…/task-284/raw/11-recipe-check-self-mode-old-pin-9d7b0eeb20d8-284-devops-2026-12-06.log`, five leading spaces
included (the instrument's own family line below them reads `family libpaho-: declared 2, installed 0, undeclared 0`):

```
     MISSING FROM THE IMAGE: libpaho-mqtt-dev
     MISSING FROM THE IMAGE: libpaho-mqttpp-dev
```

A green here is a gate because the check still goes red on the image it should go red on; a negative control
that no longer complains is not a gate.
**The block names the tree and the image it was measured against — quote the block whose tree and image
match yours, never a bare count, and re-run the instrument rather than carrying a number to another tree.**
**Superseded measurements of this same check are not kept on this page.** They are in
`team/epic/epic-1-ros2/artifacts/image-pins.md`, which records every pinned image with its recipe hash,
its self-mode fingerprint, and what superseded it.

**What that check cannot see, stated where the check is quoted:** it asserts **declared ⊆ installed**.
A package the launch graph needs that no recipe line declares is invisible to it by construction, and
the reverse direction (the `undeclared:` count printed above — the base image plus apt's closure) is
reported, never asserted. So a green step 4 is not a statement that the image can
start the graph; the graph-side check is `dep_crosscheck`, which reads manifests and launch trees, not
the image.

## CAN bus integration tests — vcan on the host, and what a container can do

The recipe in this directory declares `can-utils` (candump/cansend/cangen) and `socat` (PTY
relays) because the integration-test emitters for the CAN-adjacent nodes need them (researcher
flag F-3). The tools are the image's half; **the link is the host's**. Two facts decide everything
else, and both were measured on this host on 2026-12-08 (transcripts:
`team/epic/epic-1-ros2/artifacts/task-D6-dev-vcan/raw/20-vcan-netadmin-devops-2026-12-08.log`
and `…/21-vcan-nocap-contrast-devops-2026-12-08.log`):

- **The host kernel autoloads `vcan` on demand.** No CAN-family module is loaded at rest —
  `/proc/modules` is the kernel's own view and is not namespaced, and it lists none — yet
  `ip link add dev vcan0 type vcan` inside a container exited **0** (`link/can`, mtu 72): the
  kernel loaded the module itself when the link type was first requested. "No modules loaded" is
  not "no vcan support"; the on-demand test is the measurement that answers.
- **A container needs `--cap-add NET_ADMIN` to create the link, and `ip` (iproute2) to ask.**
  With the cap the add exits 0; without it the same command answers `RTNETLINK answers: Operation
  not permitted` and exits **2**. The recipe does **not** declare iproute2 (measured: no `ip` in
  the image), so a test that creates a link inside the container installs it at test time
  (`apt-get install iproute2`) — or the link is created on the host and shared in. The guard on
  this host allows `--cap-add NET_ADMIN` (measured, not assumed).

The host-side recipe — robot host or CI host, as root. A container cannot do any of it: no
`/lib/modules`, no `CAP_SYS_MODULE`, no kmod tools (all measured):

```bash
modinfo vcan                            # the module must exist on the host; if it does not, that
                                        # is a host-admin fact and no container change fixes it
ip link add dev vcan0 type vcan         # exit 0
ip link set up vcan0                    # exit 0
candump vcan0 &                         # then the pair that proves the link both ways:
cansend vcan0 123#DEADBEEF
```

Persisting the link across reboots is a host-admin decision (module-load + link-creation hooks);
nothing here prescribes it, and no recipe line can do it.

The container shapes:

| shape | flags | what it is for |
|---|---|---|
| container-local vcan | `--cap-add NET_ADMIN`, no `--net=host` | emitter + listener in one container; the link dies with the container and is invisible to the host and to other containers — measured working on this host |
| host vcan shared in | `--net=host` (add `--cap-add NET_ADMIN` only if the container itself creates links) | a link created by the host recipe above, seen by host processes and containers alike |

`--net=host` puts the container on the host's network stack, so a vcan0 the host created is simply
there and `candump`/`cansend` inside the container talk on it. Without it a container has its own
network namespace: the host's vcan0 is invisible, and a vcan0 the container creates stays inside.

What this section does not claim: nothing here was measured on arm64, and nothing here exercises a
CAN controller — vcan is a virtual link with no controller behind it, which is exactly what the
emitters need and exactly what it is not.

## What this page does not cover

- **It does not verify any image except the one it names.** The build command above is verified against
  the image id printed in the footer, at the **recipe content** the footer names; nothing here proves
  that a tag — including `striga-ros2-dev:jazzy-amd64` — still resolves to that image. **Pin by id.**
- **It does not cover the production image path at all** — `docker/Dockerfile.proxy` is built by Gitea
  Actions on an arm64 runner and is devops's (rule 16).
- **It says nothing about arm64 packaging.** The arm64 apt index has never been checked for the nav2
  planner debs; nobody may claim arm64 until it is.
- **The container form, the entrypoint rule and the cleanup pair are not here** — they are owned by
  [../AGENTS.md](../AGENTS.md).

Verified at `461b447f9319790e0b05438e91c561a331a4c3d6` on 2026-12-06 · linux/amd64 · image
`sha256:a41bcaf095f5ebf4c576500c37d2a44a4c77a59c331db1c4c66a4a4a70cfa5fd`. **That SHA is the commit the
recipe-vs-image and cold-build blocks above were run against — it is not the commit that carries this page, and
a page cannot stamp its own commit. The commit that carries this page changes markdown only: the recipe blob at
it is `70e8cbfe04d61e097caa88a34ffa0520b42a23c1`, byte-identical to the one at the measured SHA.** The image
build ran earlier still, at **`5589678b318823ac54081c96430046002867d33e`**, in a clean worktree
(`porcelain_lines=0`), so on this pin the commit id *does* witness the file that was built: recipe blob
`8761e6d4e934476d08d2b11a3677bc4f2f790487`, content sha256
`49974ee7711b94d68a68dc6340bd0b20e0ebfc0269b8c6ee9e684c587ea89da4`. `461b447` differs from `5589678` in
comment and blank lines only — **the recipe's non-comment, non-blank lines are byte-identical at both, sha256
`76271e38a201e89bf9cdb2b40f227bd555cc0ac50f61792db25f2ef4b23f2de1`, `diff` empty** — which is why the image was
not rebuilt for a comment, and why the check was re-run against the tip instead. **Pair a recipe with an image
by the recipe's content hash; a commit id pairs them only when the transcript says the build ran at that
commit.** Every pin field, the superseded pin (`9d7b0eeb20d8…`, kept and untagged), the developer's
hand-derived image, and every block this page has retired live in
`team/epic/epic-1-ros2/artifacts/image-pins.md`. **What this page still does not verify:** `run.sh` (see the
dev-container section — the four lines named there are why it cannot run here); and the image build, the cold build and the
recipe check above have **no witness other than their author's transcripts** — the recipe check is the one
part a reader can re-run in minutes, and should. **Standing rule, not a note to one reviewer:** whoever quotes
a measured block from this page re-runs the instrument in their own tree and names their own tree and image —
a line here is evidence of one run, never permission to carry a number to another tree. **Nothing on this page
says anything about arm64**, including the two Paho names this recipe now declares.
