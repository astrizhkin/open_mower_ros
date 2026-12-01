# Dev harness — build, start the simulation, prove it moves

Not production. Nothing here is referenced by `Dockerfile`, `Dockerfile.incremental`
or `Dockerfile.proxy`, and nothing here is installed on a mower (rule 16).

Plain `docker`, no compose. Run from anywhere; the workspace root is `$WS` if you set
it, otherwise it is derived from this directory.

**If you are running from inside another container or an agent sandbox**, the path
this shell sees is not always the path the Docker daemon sees, and the daemon
validates bind sources against *its* filesystem. `sim-up.sh` probes that first and
tells you; the fix is to pass the daemon's path:

```bash
WS=/path/the/daemon/sees bash src/open_mower_ros/docker/dev/sim-up.sh
```

**How to find that path:** run it once **without** `WS`. The guard denies the bind and
the denial names the allowed root — read the path out of that error and use it.
(`docker inspect` on another container is not an option here: the guard denies it.)


## Prerequisites (all three must already be true)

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

## Start

```bash
bash src/open_mower_ros/docker/dev/sim-up.sh
```

Creates `omqa-net`, starts `omqa-broker` (eclipse-mosquitto:2 with
`mosquitto.dev.conf`) and `omqa-dev` (the sim container), copies the map fixture and
`botctrl.py` into the container, and launches `roslaunch` in the background.

`--gui` is accepted but refuses with exit 2: rviz needs an X11 bind and host
networking, both denied by the Docker guard in this workspace (TEAM.md §1.2).

## Prove it moves

```bash
bash src/open_mower_ros/docker/dev/smoke.sh
```

Readiness gate → `botctrl status --once` → one `start-mowing` → 60 s motion check on
`/cmd_vel` (judged) and `/joy_vel` (reported). Exit 0 = green. It calls `sim-up.sh`
itself if nothing is running, so this one command is the whole test.

| exit | meaning |
|---|---|
| 0 | green — every judged reading met its own expectation |
| 1 | not green — a measurement failed, or the stack never came up |
| 2 | `--gui` was asked for (not possible here) |
| 3 | **not a clean run** — a precondition of the test itself failed (e.g. the stack was already `MOWING`, so the command cannot be exercised) |
| 4 | **environment** — the harness could not reach the container, or could not start the measurement (`BLOCKED BY EXEC TEARDOWN`). No measurement was taken, so there is no verdict about the product |

A red with exit 3 or 4 is not a product failure. Read the line above it.

**What has actually been observed, and when.** Each row is a specific run on this
host (x86 + qemu-aarch64, Docker guard), with the commit the page and scripts were at.
If a row does not match what you are seeing, the host changed — not the page.

| leg | observed | at |
|---|---|---|
| `sim-up.sh` bring-up (broker, container, fixture, botctrl copy, roslaunch started) | green, runs 8–10 | 2026-12-01, `d06b1f0`–`529072d` |
| readiness gate (3 nodes + live `/mower/status`) | green in **run9 (+3 s)** and **run10**; **did not come up** in QA's cold run the same evening | 2026-12-01, `529072d` / `83a42b0` |
| `botctrl status --once` and `start-mowing` | green: `IDLE` → published `mower_logic:idle/start_mowing`; in run2 the state then went `MOWING` and the pose moved | 2026-12-01, `b3093a7` (run2) and `529072d` (run10) |
| `/cmd_vel` motion measurement | **never observed green** — blocked, see below | — |

The readiness row is the honest one: it worked minutes before QA ran it and not
during their run. That is the environment varying, and it is why the rows carry
dates. Do not read "green" here as a promise about your minute.

**Known blocked leg.** Under the Docker guard as it behaves on this host, the 60 s
motion check's detached process is torn down before it can measure, and `smoke.sh`
exits **4** with `BLOCKED BY EXEC TEARDOWN` after three bounded attempts (observed in
run10 at `529072d`). If you hit exit 4, **that is the known blocker — report it, do
not work around it**, and do not treat it as a failure of the simulation.




**Timing:** the brief's "under two minutes" does not hold under QEMU emulation —
roslaunch alone takes several minutes there. The readiness wait is bounded by
`READY_WAIT` (**default 300 s**, and the script and this page must agree — when the
script defaulted to 600 while the page said 300, the smoke phase ran **666 s** in
QA's cold run, over the 10-minute cap in TEAM.md §4.5). Every step prints its
elapsed time, so a slow machine shows up as a number instead of a mystery. On native
arm64 the same script is expected to be far quicker; that has not been measured here.
Measured on this host (x86 + qemu-aarch64): readiness gate **69 s** from a stack that
was already launching, **3 s** in run9; the full `smoke.sh` including the 60 s motion
window ran **~270 s** when the stack came up, and **666 s** when it did not.


**Re-running smoke.sh needs a fresh stack.** `mower_logic` dispatches an action to the
*current* behaviour, so a stack left `MOWING` by the previous run cannot exercise the
mowing command at all. `smoke.sh` checks the state first and exits **3** with
"NOT A CLEAN RUN" rather than waiting for a state that will never arrive:

```bash
bash src/open_mower_ros/docker/dev/sim-down.sh
bash src/open_mower_ros/docker/dev/sim-up.sh
bash src/open_mower_ros/docker/dev/smoke.sh
```


## Teardown (part of the test, not an afterthought)

```bash
bash src/open_mower_ros/docker/dev/sim-down.sh
```

Removes `omqa-dev`, `omqa-broker`, `omqa-net`, and prints what is left: containers,
networks, the two host directories that must be unchanged, and any `.bag` under
`striga-container/`. It does **not** delete host bags — the owner's `ros_home/`
legitimately holds `autoload.bag` and `checkpoint.bag`, and a harness that deletes
files it did not create is not a harness.

## botctrl on its own

`botctrl` is the product's MQTT door — the same one the app uses. It lives in
**`striga_cli/ros/botctrl.py`**, not in this repo; `sim-up.sh` copies it to
`/tmp/botctrl.py` inside the container.

```bash
docker exec omqa-dev python3 /tmp/botctrl.py status --once
docker exec omqa-dev python3 /tmp/botctrl.py start-mowing
docker exec omqa-dev python3 /tmp/botctrl.py pose --duration 60 --csv /tmp/pose.csv
docker exec omqa-broker mosquitto_sub -h localhost -t 'robot_state' -W 5   # broker side
```

## What is a measurement and what is a sim constant

| reading | status |
|---|---|
| `/cmd_vel` sample count and peak | **measured on the wire** — this is the proof the command reached the behaviour |
| `/joy_vel` | **measured, but silent by design** — `OM_TELEOP_ENABLED=False`, so nothing publishes it; reported, never judged |
| pose / position deltas | **sim dead reckoning** — GPS is not published in simulation, so drift is expected and is a finding, not a bug |
| blade / mowing behaviour | **not modelled** — `OM_ENABLE_MOWER=False`; a run that "proves the blade" is proving nothing |
| map used | the owner's `striga-container/ros_home/map.geojson`, **copied** into the container's `/tmp/ros` |

## Things that will bite (all verified, none invented)

- **`--env-file` does not strip quotes.** `striga.env` carries `OM_BODY="STRIGA"` and
  the container receives the literal `"STRIGA"`, which aborts roslaunch on a missing
  hardware yaml. `sim-up.sh` re-declares the affected variables with `-e` after
  `--env-file`. **Never edit the owner's env file to fix this.**
- **`ROS_HOME=/tmp/ros` with nothing bind-mounted there.** roslaunch's node cwd is
  `ROS_HOME`, and `mower_map_service` / `MowingBehavior` write there. A previous run
  that bind-mounted the owner's `ros_home` overwrote their `autoload.bag`,
  `autoload.geojson` and `checkpoint.bag`.
- **The map fixture must be seeded.** `mower_map_service` resolves the map filename
  against the node cwd; with no `map.geojson` in `/tmp/ros` the run fails as a
  mowing-path failure when it is really a harness gap.
- **`OM_MQTT_PORT` is overridden to 1883.** The owner's env file says `11883`, which
  nothing listens on in this topology (TEAM.md §4.4 calls it a standing oddity; it is
  reported, not fixed).
- **`docker exec` through the guard occasionally resets its socket.** `smoke.sh`
  retries four times and prints each failure. A red run that prints retry lines is a
  harness artifact, not a product failure — check before filing it.
- **The guard can also kill a long-lived detached process**, which is how the stack
  is started here. `sim-up.sh` confirms roslaunch is actually running before saying
  "up", and `smoke.sh` restarts it (bounded) if it disappears. If that keeps
  happening the run stops with **`BLOCKED BY EXEC TEARDOWN`** and that is the
  result — report it. There is deliberately **no** mechanism here to make a process
  outlive the exec channel: a harness that only produces numbers because a process
  slipped past a teardown the environment imposed has put that environment in its
  dependency graph, and it is reporting a result it did not obtain. The structural
  answer, if this host needs one, is to make the stack the container's main process
  so every `docker exec` is short — a design decision, not a workaround.


- **`ros2` is not involved.** This harness is the ROS 1 simulation inside the ROS 1
  graph. ROS 1 and ROS 2 are separate graphs and no message crosses between them
  (plan §2e).
