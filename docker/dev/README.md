# Dev harness — build, start the simulation, prove it moves

Not production. Nothing here is referenced by `Dockerfile`, `Dockerfile.omdebug`,
`Dockerfile.incremental` or `Dockerfile.proxy`, and nothing here is installed on a mower (rule 16).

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
the denial names the **allowed root** — not the workspace path. Append `/striga` to the
root it prints. Worked example, from this host's actual denial
`outside allowed roots [/home/andy/Projects/dsh/dsh-workspace]`:

```bash
WS=/home/andy/Projects/dsh/dsh-workspace/striga bash src/open_mower_ros/docker/dev/sim-up.sh
```

(`docker inspect` on another container is not an option here: the guard denies it, so the
denial is the only instrument.)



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


## Prove it moves

```bash
bash src/open_mower_ros/docker/dev/smoke.sh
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
bash src/open_mower_ros/docker/dev/sim-down.sh
bash src/open_mower_ros/docker/dev/sim-up.sh
bash src/open_mower_ros/docker/dev/smoke.sh
```


## Teardown (part of the test, not an afterthought)

```bash
bash src/open_mower_ros/docker/dev/sim-down.sh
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


## botctrl on its own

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

## What is a measurement and what is a sim constant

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

## Things that will bite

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
  `PARAMS_PATH` is a reader (`rosparam command="load"` / `--params-file`), and the
  deployed-params freshness gate (task-244, runner step 12) exists to detect exactly
  such a change — a harness that could write those files was both suspect and
  witness. If a future run needs to change a parameter, it copies the file inside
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



- **`ros2` is not involved.** This harness is the ROS 1 simulation inside the ROS 1
  graph. ROS 1 and ROS 2 are separate graphs and no message crosses between them
  (plan §2e).
