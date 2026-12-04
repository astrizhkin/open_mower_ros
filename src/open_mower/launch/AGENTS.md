# src/open_mower/launch/ — agent guide

The launch tree: the product-form start, its two variants, and the gates that read the launch tree and
the live ROS graph. Every switch, every variable, and what each one costs: [README.md](README.md).

**Start the product through the package, never by file path.** `ros2 launch open_mower
open_mower.launch.py` proves the package resolves; a path start proves only that one file parses. The
workspace overlay must be sourced first — the image entrypoint sources `/opt/ros/jazzy` only, and a
start that cannot resolve `open_mower` is a harness fault, not a tree fact. The build that produces the
overlay is owned by the repository root: [../../../AGENTS.md](../../../AGENTS.md). The container form is
owned by [../../../docker/AGENTS.md](../../../docker/AGENTS.md).

## The product-form start — red on this branch, and that is the point

**The block used to be printed in a form that cannot be copied.** Run exactly as this page printed it —
`OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py`, nothing else in the environment —
and it dies before it resolves a single package, so the marker printed under it was not reproducible
from the command printed above it:

```bash
cd /ws                                     # the image's shell starts at /, not at the mount
source install/setup.bash
OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py
# exit 1 — and red for an environment reason, not a tree fact. The launch dies while it is BUILDING
# the description; no process is ever started; launch lifetime 505 ms:
#    [ERROR] [launch]: Caught exception in launch (see debug for traceback): Caught multiple exceptions when trying to load file of format [py]:
#     - MissingEnvironment: OM_USE_RELATIVE_POSITION is not set. roslaunch's $(env OM_USE_RELATIVE_POSITION) refuses to start the graph over this, and this launch reproduces that on purpose: a mower that starts with a default here is a mower configured wrong.
#     - InvalidFrontendLaunchFileError: The launch file may have a syntax error, or its format is unknown
# transcript: raw/11-product-start-no-env-bf1a47d-arch-245-2026-12-04.log
```

**The environment is part of the command, so it is printed as part of it.**
`launch/ros2/open_mower.launch.py` reads its configuration through `om_env.required(...)`, which
reproduces roslaunch's `$(env NAME)`: an unset name raises before any process starts, deliberately — a
mower that boots on a default here is a mower configured wrong. The pinned record of which names are
`required`, `defaulted` or `optional` is `OM_ENV_NAMES.txt`, which since task-256 lives in the harness
area at `team/tools/launch/` (it is the input of `env_parity.py`, an instrument CI does not invoke),
and `launch/README.md` owns the matrix. The
container form — bind source, `--platform`, entrypoint, cleanup — is owned by
[../../../docker/AGENTS.md](../../../docker/AGENTS.md); what belongs **here** is the env contract,
because the launch tree is what demands it.

```bash
# host shell. $WS is the docker-daemon view of the workspace (TEAM.md §1.1); <image-ref> is the
# pinned dev image, passed as an argument — never hard-coded into the command.
export WS=/home/andy/Projects/dsh/dsh-workspace/striga
docker run --rm --platform linux/amd64 \
    --env-file "$WS/striga-container/striga.env" \
    -e OM_BODY=STRIGA -e OM_GAMEPAD=xbox_bt \
    -e OM_HW_SIMULATION=True -e OM_ENABLE_RECORDING=False \
    -e ROS_DOMAIN_ID=45 -e PARAMS_PATH=/data/mower_params \
    -e RECORDINGS_PATH=/tmp/recordings -e ROS_HOME=/tmp/ros \
    -v "$WS/wt-<id>":/ws \
    -v "$WS/striga-container/mower_params:/data/mower_params:ro" \
    <image-ref> \
    bash -lc 'cd /ws && source install/setup.bash && ros2 launch open_mower open_mower.launch.py'
# exit 1. the marker — the package the launch dies naming — copied from the transcript
# (the transcript records it as a grep hit, `11:[ERROR] …`; the grep prefix is not part of the line):
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package 'joy' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
# transcript: raw/12-product-start-sim-bf1a47d-arch-245-2026-12-04.log
```

**`--env-file` does not strip quotes**, so `OM_BODY` and `OM_GAMEPAD` are re-declared with `-e` after it
— last value wins — or a quoted value arrives as a path component that does not exist. The owner's env
file is read, never edited; `mower_params/` is mounted **read-only**; `ROS_HOME` and `RECORDINGS_PATH`
stay inside the container (TEAM.md §4.5). The marker above was produced under exactly that environment,
at `ros2_dev @ bf1a47d` (branch `ros2_dev`), and it is only quotable under it.

```bash
# hardware variant: the same command with `-e OM_HW_SIMULATION=True` removed, as striga.env ships it.
# exit 1. marker:
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package 'mower_comms' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
# launch_lifetime_ms=605
# transcript: raw/13-product-start-hardware-bf1a47d-arch-245-2026-12-04.log
# No process is started at all — this variant dies at resolution, before the first Node spawns.
# The lifetime line above is what the harness recorded; the sentence is the page's reading of it.
```

**What the red is red *for*, at `ros2_dev @ bf1a47d` (branch `ros2_dev`).** The two variants are red
for different reasons and the page should say so. The **hardware** variant never gets past resolution:
zero processes. The **simulation** variant spawns six processes — `mower_comms_sim-1`,
`robot_state_publisher-2`, `controller_server-3`, `planner_server-4`, `nav2_costmap_2d-5`,
`xbot_positioning-6` — and *then* aborts on `joy`, so the red is a resolution failure that arrives
after real work has started. What those spawned processes do depends on the parameter mount, and that
is a measured difference, not a theory:

```bash
# with the owner's deployed directory mounted at /data/mower_params (the form above):
#   [mower_comms_sim-1]   what():  failed to initialize rcl: Couldn't parse params file: '--params-file /data/mower_params/comms_params.yaml'. Error: Cannot have a value before ros__parameters at line 6, at ./src/parse.c:800, at ./src/rcl/arguments.c:415
#   [xbot_positioning-6]  what():  failed to initialize rcl: Couldn't parse params file: '--params-file /data/mower_params/localization.yaml'. Error: Cannot have a value before ros__parameters at line 8, at ./src/parse.c:800, at ./src/rcl/arguments.c:415
# both exit code -6. transcript: raw/12-product-start-sim-bf1a47d-arch-245-2026-12-04.log
```

Those two files are ROS 1 parameter files; ROS 2 refuses a value before `ros__parameters`. Overlaying
the repo's ROS 2 **wraps** (`src/open_mower/params/deployed/`, the files the fifth gate below compares)
on those two paths removes both parse aborts — measured: `Couldn't parse params file` count **0**, and
both nodes print their own init lines (`[mower_comms_sim] Wheel radius [m]: 0.145000`,
`[xbot_positioning] Will use configured accelerometer bias: …`) before the launch aborts on the same
`joy` marker. They then die during teardown, and **the death mode is not stable across runs**:
`xbot_positioning` exited **-11** in one run and **-6** in the next, and `mower_comms_sim` exited **1**
looping `Waiting for robot pose service` against an invalid context. Transcripts:
`raw/15-product-start-sim-wraps-mounted-bf1a47d-arch-245-2026-12-04.log`,
`raw/16-window-under-wraps-sim-run1-bf1a47d-arch-245-2026-12-04.log`,
`raw/16-window-under-wraps-sim-run2-bf1a47d-arch-245-2026-12-04.log`,
`raw/17-death-context-sim-wraps-bf1a47d-arch-245-2026-12-04.log`. **Why** they die there is a separate
open question, not settled by this page; what is settled here is that at this tree the node no longer
dies at parameter parse once the wraps are mounted, and does die at teardown.

**The graph is up for a third of a second, so a client-call probe is a race.** `ros2 node list` is not
evidence anyway (TEAM.md §3.1), and the honest probe — subscribing to `/mower/measured_vel` — answered
**zero** times in four attempts spread over 66 ms to 2.9 s in either mount. Measured from the launch's
own log stamps, node-side activity spans **0.32–0.34 s** between the first and last rcl timestamp; the
launch process lives 2.2–3.6 s including teardown. A reader who gets a client-call answer on one run and
not the next is seeing that window, not a change in the tree. Transcripts:
`raw/14-client-call-window-sim-bf1a47d-arch-245-2026-12-04.log`,
`raw/16-window-under-wraps-sim-run1-bf1a47d-arch-245-2026-12-04.log`.

**The marker set is a snapshot of this commit, and it is expected to move.** The parameter work in
flight mounts the repo-side `params/deployed/` wraps in place of the owner's directory inside the
harness — a mounting fact about the test, not yet a change to the launch tree. If that lands in the
launch tree, the aborts named above are the ones most likely to change. Re-run the two commands and
re-quote from your own run before repeating either marker on another branch.

**`cd /ws` is not decoration here.** The image's shell starts at `/`; `source install/setup.bash`
from `/` fails, and a start that cannot resolve `open_mower` is a harness fault, not a tree fact —
it would look exactly like the red above and name a different package.

**`ros2 launch`'s exit code is never the verdict.** Both variants exit **1** here, and so did the
start at every earlier tip this page has quoted — the code carries no information the marker does not.
The marker is a property of **the commit and the mount it was produced under**, not of the epic: at
`e4ece25` (branch `ros2_dev`) the sim marker was `mbf_costmap_nav`, at `bf1a47d` it is `joy`, and the
hardware marker has been `mower_comms` at both. Record the commit — and the parameter mount — beside the
marker every time you quote it.

The variant switches this tree reads: `OM_HW_SIMULATION` (simulation vs hardware), `OM_TELEOP_ENABLED`,
and `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`} — the last one selects an include file by
name, so a typo is a hard error, not a default. `launch/README.md` owns the full env matrix; it is not
repeated here, and a second copy of that table in this repository is a known twice-seen failure mode.

## What the package installs — and the probe that proves it

`../CMakeLists.txt` installs `launch params rviz config` into `share/open_mower`. It excludes `tools/`
(test scaffolding) and, since task-223, every `*.launch`: the ROS 1 roslaunch tree is not product on this
branch and must not be reachable by a start command. `ros2 launch <pkg> <name>` matches file names
**exactly**, over the whole share directory, with no extension appended — so an installed
`launch/open_mower.launch` is what `ros2 launch open_mower open_mower.launch` reaches, ahead of the
product file `launch/ros2/open_mower.launch.py`. The ROS 1 tree is still in the source tree as the
migration reference [`README.md`](README.md) is transcribed from; it is simply not installed.

```bash
cd /ws                                     # the image's shell starts at /
source install/setup.bash
find install/share/open_mower -name '*.launch' -print
# exit 0, no output — no ROS 1 roslaunch file from this package is installed.
find install -name '_move_base.launch'      # exit 0, no output.
find install -name '*.launch.py' | wc -l    # exit 0, prints 24
find install/share/open_mower/launch -maxdepth 1 -type f | sort
# exit 0, exactly two files: AGENTS.md  README.md
find install/share/open_mower/launch -type f | wc -l
# exit 0, prints 27 — every file this package installs under share/open_mower/launch, recursively.
# The -maxdepth 1 probe above prints only the two files sitting at the top of that directory, so any
# count larger than two has to come from this form. If you are not printing this command, do not
# print a number it would have to explain.
```

**Two probe forms that lie, both seen while writing this block.** The install-wide `find install -name
'*.launch'` is **not** this package's probe: it returns
`install/share/mower_simulation/launch/_mower_simulation.launch`, a second package's ROS 1 file with its
own install rule and its own task. And the glob `'_move_base.launch*'` is **not** the discriminator the
task's acceptance line suggests — it matches the **ROS 2** file
`install/share/open_mower/launch/ros2/include/_move_base.launch.py`, which is installed and should be. Use
the exact name.

**Measured at `task/223-ros1-launch-install @ 653e66c` on 2026-12-04**, in the container
(`--platform linux/amd64`, image `sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`),
immediately after `./docker/branch-check.sh --image <the same ref>` printed
`BRANCH CHECK PASSED: 8 steps, every one exit 0.` and step 6 printed
`Summary: 9 packages finished [2min 33s]`. Every line above printed exactly what its comment says.
Transcripts: `raw/01-branch-check-653e66c-dev-223-2026-12-04.log` and
`raw/02-install-probes-653e66c-dev-223-2026-12-04.log`, under
`team/epic/epic-1-ros2/artifacts/task-223/`. **Who ran it: me, this page's author** — so by this
repository's own migration rule, a command verified only by the person who wrote the sentence about it is
not yet verified, and an independent re-run is what closes that.

**The same run settled the name question.** With the overlay sourced, calling
`get_share_file_path_from_package` for package `open_mower`, file name `open_mower.launch`, raises
(transcript: raw/02-install-probes-653e66c-dev-223-2026-12-04.log) `FileNotFoundError: file 'open_mower.launch' was not found in the share directory of package 'open_mower' which is at '/ws/install/share/open_mower'`, while `open_mower.launch.py`
resolves to `/ws/install/share/open_mower/launch/ros2/open_mower.launch.py`. So the ROS 1 file no
longer shadows the product start — and the `CMD ["ros2","launch","open_mower","open_mower.launch"]`
in `docker/Dockerfile` and
`docker/Dockerfile.proxy` now fails outright instead of loading a ROS 1 graph. **That CMD is production
image surface, owned by devops, and needs `.py`; nothing on this page fixes it.**

**Re-measured at `ros2_dev @ bf1a47d` (branch `ros2_dev`) on 2026-12-04, by a stranger to this page**
(task-245), in a fresh container (`--platform linux/amd64`, image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`) immediately after
`./docker/branch-check.sh --image <the same ref>` printed `BRANCH CHECK PASSED: 9 steps, every one exit
0.` and step 6 printed `Summary: 9 packages finished [2min 33s]` — cold, fresh tree, native amd64.
Every line above printed exactly what its comment says, the recursive **27** included, and both lying
forms reproduced: the install-wide `*.launch` probe returned
`install/share/mower_simulation/launch/_mower_simulation.launch`, and `'_move_base.launch*'` returned
`install/share/open_mower/launch/ros2/include/_move_base.launch.py`. Transcripts:
`raw/09-branch-check-bf1a47d-arch-245-2026-12-04.log` and
`raw/10-install-probes-bf1a47d-arch-245-2026-12-04.log`, under
`team/epic/epic-1-ros2/artifacts/task-245/`. That is the independent re-run the paragraph above says
this block was waiting for; the 8-step line it quotes stays true at `653e66c`, where it was measured.

**Do not score `grep -rn move_base_flex install/` as a pass/fail line:** it printed **47** lines after this
change and is not expected to reach zero — it survives in ROS 2 launch files, in nav2 and
`ftc_local_planner` parameter provenance comments that name the deleted files *as deleted*, in six rviz
configs, and in this package's own two markdown files. Re-counted at `bf1a47d`: still **47**
(`raw/10-install-probes-bf1a47d-arch-245-2026-12-04.log`). The claim the probes above exist to test is
narrower: **no installed file carries a live `file=` / `rosparam` reference to a parameter file this branch
deleted** — measured: 0.

## The launch-side gates

Two instruments live in `launch/tools/`, so they are owned **here**, not by
[../../../tools/AGENTS.md](../../../tools/AGENTS.md): `dep_crosscheck.py` (runner step 8) and
`deployed_params_check.py` (runner step 9), plus the pinned node lists they read. Run them from the
**repository root inside the container, `/ws`** — the image's shell starts at `/`, and from there
`python3` cannot open the file and exits **2**, the instruments' own *"could not ask"* code, for a
non-defect.

Three more used to sit in that directory and no longer do (`TEAM.md` §5 rule 19, task-256):
`expected_nodes.py`, `env_parity.py` and `ready_gate.py` are instruments nothing in CI invokes, so
they live in the harness area at `team/tools/launch/`, **outside the product repository**. Mount it
alongside the tree (`-v "$WS/team":/team`) and run them against it; `ready_gate.py` imports
`gate_manifest.py` from the tree, because that file is a runner dependency and stays. Their
`stub_node.py` and `stub_graph.launch.py` partners were **deleted**: their only job was to stand up
a graph, and test scaffolding does not ship in the product tree. The stub-graph and stub-node runs
quoted below keep the trees they were measured at — they are history, not commands to copy.

```bash
cd /ws                                     # the image's shell starts at /
python3 -B src/open_mower/launch/tools/dep_crosscheck.py
# exit 0. proving line:
# VERDICT: PASS — every difference between the three statements is explained
# the line above it names what was examined, and that line is part of the proof — read the count:
# DEP CROSS-CHECK: examined L=27 E=27 P=17 ; differences 16 (explained 16, unexplained 0, stale allow-list 0)
# transcript: raw/18-gates-tip-bf1a47d-arch-245-2026-12-04.log
# A stale allow-list entry is a failure, not a comment: an entry that explains nothing is a
# statement about the tree that has stopped being true.

python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant simulation
# exit 0. proving line:
# # distinct node names: 15 ; rows: 15 ; duplicated names: none
# transcript: raw/18-gates-tip-bf1a47d-arch-245-2026-12-04.log
# re-run from the harness area at task-256's tip with `-v "$WS/team":/team` added to the container:
# same 15 names, same 15 rows, exit 0
# transcript: team/epic/epic-1-ros2/artifacts/task-256/raw/regen-node-lists-dev-256-2026-12-04.log

python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant hardware
# exit 0. proving line:
# # distinct node names: 19 ; rows: 19 ; duplicated names: none
# transcript: raw/18-gates-tip-bf1a47d-arch-245-2026-12-04.log
# Both lists are DERIVED artifacts: a hand-edited list stops being a check. Any change under
# launch/ros2/** is not done until this has run and the lists have been regenerated.
# The generator lives outside the product tree now; the lists it writes stay in it, because
# runner step 8 reads them. `--names-file <path>` overrides the pinned OM_* list.

python3 -B /team/tools/launch/env_parity.py check \
    src/open_mower/launch src/open_mower/launch/ros2 /team/tools/launch/OM_ENV_NAMES.txt
# exit 0. proving line:
# VERDICT: PASS — same name set, 0 renamed, 0 dropped. 14 kind-set difference(s) listed; 0 of them change whether a name is hard-required, and those are the ones to read.
# transcript: raw/18-gates-tip-bf1a47d-arch-245-2026-12-04.log
# re-run from the harness area at task-256's tip, native, from the workspace root — same verdict:
# python3 -B team/tools/launch/env_parity.py check wt-<id>/src/open_mower/launch \
#     wt-<id>/src/open_mower/launch/ros2 team/tools/launch/OM_ENV_NAMES.txt
# transcript: team/epic/epic-1-ros2/artifacts/task-256/raw/moved-tools-native-dev-256-2026-12-04.log
```

### The stub-graph runs — historical, not runnable at this tip

`stub_node.py` and `stub_graph.launch.py` were deleted by task-256 (`TEAM.md` §5 rule 19: test
scaffolding whose only job is to stand up a graph does not ship in the product tree). The blocks
below are kept **as the record of the runs that were taken**, at the trees named beside them; the
commands in them cannot be copied at this tip because the files they name no longer exist. The
readiness gate they fed still exists — it is `team/tools/launch/ready_gate.py`, run from the
harness area against the tree — and its green was always a green **against stubs**.

The gate needs a graph in the same container (no host networking under the guard), so the stub
process and the gate shared one `docker run`:

```bash
python3 -B src/open_mower/launch/tools/stub_node.py --from-manifest \
    src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt &
sleep 20                                   # the stubs need a moment to register on the graph
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt --stubs
# exit 0. proving line — the "AGAINST STUBS" clause is part of the gate's line, not a footnote:
# VERDICT: PASS — 15 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
# transcript: raw/20-stub-green-bf1a47d-arch-245-2026-12-04.log
```

**The same pairing through the launcher was red at `bf1a47d`, and the launcher — not the gate — was what
was wrong.** An earlier version of this page printed that pairing with `# exit 0`. Copied verbatim at
that tip it exits **1**:

```bash
ros2 launch src/open_mower/launch/tools/stub_graph.launch.py \
    manifest:=src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt &
sleep 20
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt --stubs
# exit 1:
#    MISSING  joy
# VERDICT: FAIL — 14 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
# transcript: raw/21-launcher-form-bf1a47d-arch-245-2026-12-04.log
```

The reason was in the launcher's own source at that tip: it declared `manifest` with
`default_value=EXPECTED_NODES.txt` and then hard-coded that same path in its `ExecuteProcess` cmd, so
the `manifest:=` you passed was **ignored** and the graph it started was the **union** — which omits
`joy` while the simulation list requires it. A union-built graph says so itself, and this run printed
both warnings — in full, because an abbreviated warning is not a quote of anything:

```
[stub_graph-1] [WARN] [1796365544.691623607] [rcl.logging_rosout]: Publisher already registered for node name: 'mower_comms'. If this is due to multiple nodes with the same name then all logs for the logger named 'mower_comms' will go out over the existing publisher. As soon as any node with that name is destructed it will unregister the publisher, preventing any further logs for that name from being published on the rosout topic.
[stub_graph-1] [WARN] [1796365544.750033778] [rcl.logging_rosout]: Publisher already registered for node name: 'joy_teleop'. If this is due to multiple nodes with the same name then all logs for the logger named 'joy_teleop' will go out over the existing publisher. As soon as any node with that name is destructed it will unregister the publisher, preventing any further logs for that name from being published on the rosout topic.
```
Transcript: `raw/21-launcher-form-bf1a47d-arch-245-2026-12-04.log`. The clock stamps are part of the
lines; they are the only part of these two lines that differs from run to run.

The launcher was still running when the gate spoke; I killed it and it exited **143**, which is not a
verdict — the same rule as the product start above.

**The control that made that green cost something** — the identical gate command, no graph in the
container (the gate itself still runs, from the harness area; only the stub start is gone):

```bash
python3 -B /team/tools/launch/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt --stubs
# exit 1:
# VERDICT: FAIL — 0 of 15 nodes present, 0 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
# transcript: raw/22-no-stub-control-bf1a47d-arch-245-2026-12-04.log
```

**The gate refuses the committed union manifest.** At `bf1a47d` it refused it **by its symptoms** —
the duplicate names — because the committed union file carried no marker line then:

```bash
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.txt --stubs
# exit 2 — a manifest error, not a verdict:
# MANIFEST ERROR: these node names appear in more than one row: joy_teleop, mower_comms
#   refusing to report a verdict — one live node would satisfy every copy.
# transcript: raw/19-union-refused-bf1a47d-arch-245-2026-12-04.log
```

At task-256's tip the same instrument, run from the harness, refuses it **by the marker the file
carries**, which is the mechanism `gate_manifest.py` owns:

```bash
python3 -B team/tools/launch/ready_gate.py \
    --manifest wt-<id>/src/open_mower/launch/tools/EXPECTED_NODES.txt
# exit 2 — refused before the graph was asked anything, naming both gate inputs:
# MANIFEST ERROR: wt-<id>/src/open_mower/launch/tools/EXPECTED_NODES.txt carries the header `NOT A GATE INPUT` — it is the union of the two mutually exclusive variants, a review aid, not a gate input.
# transcript: team/epic/epic-1-ros2/artifacts/task-256/raw/moved-tools-native-dev-256-2026-12-04.log
```

**Precision an earlier version of this page got wrong.** The union file at this tip is **not**
headerless — its own first lines already say what it is:

```
# THIS FILE IS A UNION OF MUTUALLY EXCLUSIVE VARIANTS. It is a review aid, not a
# gate input: mower_comms appears for both the hardware and the simulation branch,
```

What it lacks is the `# NOT A GATE INPUT` **marker line** that the gate branch's instrument greps for,
and at this tip no file under `launch/tools/` mentions that marker at all:

```bash
grep -c "NOT A GATE INPUT" src/open_mower/launch/tools/EXPECTED_NODES.txt
# 0
# GREP_RC=1
# transcript: raw/19-union-refused-bf1a47d-arch-245-2026-12-04.log
# exit 1, prints 0. `grep -c` exits 1 when it finds nothing — the 0 is the answer, not a broken tool.
# The transcript labels the section `== marker grep on the union file ==` instead of echoing the
# command, so the two quoted lines are the answer and the recorded return code, copied as printed.
```

The same command at `eee9aad` prints **1**, exit **0**. The union file's *status* is the same on both
trees; the *mechanism* that refuses it is not — duplicate names here, the marker line there. Name the
tree when you say which.

**At `task/209-union-list-not-gate-input @ eee9aad` the marker exists and every consumer reads it**
(branch `task/209-union-list-not-gate-input`; not an ancestor of `ros2_dev`, above). Run it in a scratch
copy of that tree — `git archive eee9aad | tar -x -C <dir>` — never by switching a branch in a worktree
someone else owns:

```bash
cd /ws
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.txt --stubs
# exit 2 — the refusal reads the file's own marker, not its symptoms, and the full message ends by
# naming both gate inputs:
# MANIFEST ERROR: src/open_mower/launch/tools/EXPECTED_NODES.txt carries the header `NOT A GATE INPUT` — it is the union of the two mutually exclusive variants, a review aid, not a gate input.
#   Gate inputs, generated by `expected_nodes.py --evaluate`:
#     EXPECTED_NODES.simulation.txt    EXPECTED_NODES.hardware.txt
# transcript: raw/06-launcher-refusals-eee9aad-arch-245-2026-12-04.log

ros2 launch src/open_mower/launch/tools/stub_graph.launch.py \
    manifest:=src/open_mower/launch/tools/EXPECTED_NODES.txt
# exit 1, before any process starts:
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): stub_graph.launch.py refuses src/open_mower/launch/tools/EXPECTED_NODES.txt: it carries the header `NOT A GATE INPUT` — the union of the two mutually exclusive variants, a review aid.
# transcript: raw/06-launcher-refusals-eee9aad-arch-245-2026-12-04.log

ros2 launch src/open_mower/launch/tools/stub_graph.launch.py
# exit 1:
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): stub_graph.launch.py needs manifest:=<pinned variant list> — there is no default on purpose, because the gate's green only means something when the stub graph and ready_gate.py read the SAME list. Gate inputs, generated by `expected_nodes.py --evaluate`: EXPECTED_NODES.simulation.txt  EXPECTED_NODES.hardware.txt.
# transcript: raw/06-launcher-refusals-eee9aad-arch-245-2026-12-04.log
```

**and there the launcher form is the green** — which is what that branch exists to buy:

```bash
ros2 launch src/open_mower/launch/tools/stub_graph.launch.py \
    manifest:=src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt &
sleep 20
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt --stubs
# exit 0. the launcher names what it started, and the gate agrees:
# [stub_graph] manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt — 15 rows, 15 stub nodes to start (TEST INSTRUMENT, not product nodes)
# VERDICT: PASS — 15 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
# transcript: raw/07-launcher-green-eee9aad-arch-245-2026-12-04.log
```

**Do not "fix" the gate on account of the FAIL above.** At this tip that 14-of-15 line is a stale
derived artifact meeting a launcher that ignores its argument: the union list omits `joy`, and the
launcher builds the union whatever you pass. Regenerate the union list or stop reading it. This page
once quoted that FAIL with **7** publisher expectations — the simulation list gained a publisher row at
`542ad10` (branch `ros2_dev`, an ancestor of every tip quoted on this page), so the PASS and the FAIL
both print **8** now.

`--stubs` is not decoration — it is what makes the verdict say it was measured against test instruments.

```bash
cd /ws                                     # the image's shell starts at /
python3 -B src/open_mower/launch/tools/deployed_params_check.py --deployed /data/mower_params
# exit 0. proving lines, copied from the transcript (task-244, at 7dc93a3):
#   comms_params.yaml        recorded 82169e8de5a4…  actual 82169e8de5a4…  MATCH
#   localization.yaml        recorded 625ca87e2228…  actual 625ca87e2228…  MATCH
# DEPLOYED PARAMS CHECK: examined 2 wraps in /ws/src/open_mower/params/deployed against /data/mower_params (6 file(s) there); match 2, sha-disagree 0, source-absent 0, headerless 0.
# VERDICT: PASS — 2 wraps examined, every recorded Source sha256 equals the deployed file's current sha256.
# transcript: raw/07-branch-check-9steps-7dc93a3-dev-244-2026-12-04.log (step 9)
# re-run by a stranger at ros2_dev @ bf1a47d: same command, same counts, exit 0
# (raw/18-gates-tip-bf1a47d-arch-245-2026-12-04.log); the runner's own step 9 at that tip is
# raw/09-branch-check-bf1a47d-arch-245-2026-12-04.log. The planted-red and could-not-ask paths below
# were dev-244's runs, not re-run here.
# The exit split is the siblings': 0 pass · 1 the answer is no · 2 could not ask. The could-not-ask
# path was proven by running it, not by reading it: `--deployed /nonexistent-deployed-dir` exits 2
# (raw/02-gate-missing-dir-rc2-7dc93a3-dev-244-2026-12-04.log); an EMPTY deployed directory also
# exits 2 — an empty mount is indistinguishable from a forgotten one, and a forgotten mount must
# never produce a verdict about the tree (raw/03-gate-empty-dir-rc2-7dc93a3-dev-244-2026-12-04.log);
# a wrap with its `Source sha256:` header deleted exits 2 (raw/04-gate-headerless-rc2-…log).
# The red was planted and proven to be caught: one recorded sha zeroed by 12 hex digits exits 1 and
# prints BOTH hashes — `recorded 000000000000… actual 82169e8de5a4… MISMATCH` — so the failure is
# actionable, not just alarming (raw/05-gate-planted-mismatch-rc1-…log); a claimed source absent
# from a non-empty deployed directory exits 1 (raw/06-gate-source-absent-rc1-…log). Plants lived in
# scratch copies under the epic's raw/, never in the instrument directory.
# The examined count prints before any verdict in every path. This gate also runs as **step 9 of the
# runner**; the ro-mount of the deployed directory that step needs is a requirement of the runner
# invocation and is owned by the root runner block — see [../../../AGENTS.md](../../../AGENTS.md),
# do not restate it here. Without that mount the runner stops red at step 9, measured:
# `BRANCH CHECK STOPPED: step 9 (deployed params vs wraps) exit 2`
# (raw/08-branch-check-no-mount-rc2-7dc93a3-dev-244-2026-12-04.log).
```

**What this fifth gate checks, and what it does not.** It checks one claim per wrap in
`src/open_mower/params/deployed/`: the `Source sha256:` in its header equals the sha256 of the
same-named file in the deployed directory (`--deployed`, read-only on both sides — the tool never
writes). It says nothing about whether the wrap's *content* is a correct value-preserving wrap of
that file, and nothing about whether the launch tree should be reading the deployed directory at
all (task-149's README owns that ruling). It exists because the wraps are generated artifacts and
the epic has now three times been bitten by an artifact nobody regenerates or compares.

## What this page does not cover

- **The start is red, and nothing here makes it green.** A red gate on a known-red tree is honest; a
  page that quietly omits the red is how the next agent mistakes someone else's known failure for their
  own.
- **The readiness gate's green was a green against stubs.** It proved the gate works and the
  expected-node list is real. It proved nothing about the product graph, which does not come up yet.
  The stub instruments that produced it no longer ship in the product tree (task-256); the gate is
  `team/tools/launch/ready_gate.py`.
- **`stub_graph.launch.py` took `manifest:=` and ignored it at `bf1a47d`** — it declared the argument
  with `default_value=EXPECTED_NODES.txt` and hard-coded that same path in its `ExecuteProcess` cmd,
  so every launcher-form stub start built the union graph whatever you passed (measured above: the
  14-of-15 FAIL and both `Publisher already registered` warnings). At
  `task/209-union-list-not-gate-input @ eee9aad` it required `manifest:=<variant list>` and refused
  the union file. Both files were deleted by task-256 as test scaffolding. The per-variant lists are
  the product gate inputs and cannot be satisfied until the product nodes exist.
- **`dep_crosscheck.py` cross-checks three statements of the package graph** — the launch tree, the
  manifests' `exec_depend`s, and the pinned node lists. It says nothing about the container image, the
  recipe, or whether a node actually runs.
- **`env_parity.py` compares name sets and kinds between the two launch trees.** It does not check that
  any name has a *value*, and it does not run anything. It lives in `team/tools/launch/` now, with its
  pinned `OM_ENV_NAMES.txt` beside it.
- **`expected_nodes.py` derives its list by executing the launch definition**, not by observing a live
  graph; the `publishes=` column is read from source, not observed. It lives in `team/tools/launch/`
  now; the lists it writes stay in `launch/tools/`.

Verified at e84607731405f71ff57a713f0ee109cc851ac06e on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` — that SHA is the tree
every command above was run against: branch `task/204-agents-wave1`, cut from
`ros2_dev @ e4ece2516ffbb5a8a7c999f1700256947f0d9b0a`, and the diff between the two is markdown
only, so every instrument above is byte-identical at both. · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e846077-developer-agents-verify-2026-12-03.md`
Re-verified cold from the page text alone at 1c00501982c0871459d106c60fe6a95d1b8c4b7b on 2026-12-03: the gates block — the four gates plus the stub start and its `sleep` — was extracted from this page and run in a fresh container starting at `/`, with no `cd` added by hand: all exit 0, and the four proving lines those commands print matched byte-for-byte in that one transcript. **Not in that pass, and not covered by that sentence:** the product-form start (it needs the build) and the two recorded reds — the manifest-error refusal and the 14-of-15 FAIL — which come from the separate runs named beside their own quoted lines (`raw/06-ready-gate-stubs-e4ece25-dev-204-2026-12-03.log`, `raw/06b-ready-gate-union-refused-and-simulation-pass-e4ece25-dev-204-2026-12-03.log`). **Who ran it: me, this page's author.** The independent pass is QA's — `team/epic/epic-1-ros2/acceptance/task-213/run.md` (session `qa-213`, 2026-12-03) ran the pages' own blocks verbatim at `task/204-agents-wave1 @ e3f4ddb`, in its own scratch copies, and reported 15 non-build command lines all exit 0 and 29 quoted output lines with 0 unmatched. That pass, not mine, is what the non-build claims on these pages rest on: a command verified only by the person who wrote the sentence about it is not verified. QA reproduced both reds independently, and ran the control the page states — the gate with no stub graph reports `VERDICT: FAIL — 0 of 15 nodes present, 0 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)` (`team/epic/epic-1-ros2/acceptance/task-213/logs/Q08-gate-no-stubs.log`) — so the green here is not free. Evidence: `team/epic/epic-1-ros2/artifacts/task-212/1c00501-cold-reader-reverify-2026-12-03.md`.

**task-240 addendum (arch-240, architect, 2026-12-04):** the union-manifest and stub-pairing
passages were rewritten on a branch cut from `ros2_dev @ d7ca4b7` (forge-confirmed at run time by
anonymous-HTTPS `git ls-remote`), markdown only. The pre-change runs were taken at `5b649fe`, the
tip when this task started and the direct parent of `d7ca4b7`; the merge between them touches
`CMakeLists.txt` and two markdown files, so every instrument and manifest these lines quote is
byte-identical at both. What I ran myself, each case in a fresh container from image id
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`, linux/amd64,
`docker run --rm` + bind mount — transcripts in
`team/epic/epic-1-ros2/artifacts/task-240/raw/`:
- the four gates at `5b649fe`: all exit **0**, every proving line above byte-identical to what the commands printed (`raw/01-gates-5b649fe-arch-240-2026-12-04.log`);
- the sim green in the page's then-current `stub_node.py` form: exit **0**, printing **8** publisher expectations — the quoted PASS line now says 8 because that is what the command prints at this tip; the simulation list gained a publisher row at `542ad10` (branch `ros2_dev`), an ancestor of `5b649fe` (`raw/03-sim-green-stubnode-5b649fe-arch-240-2026-12-04.log`);
- the pre-change union refusal (exit **2**) and the pre-change 14-of-15 pairing (exit **1**) at `5b649fe` — and the pairing's line prints **8** publishers too, so the old quote's 7 was stale in the failure line as well as the PASS line (`raw/02-union-refused-5b649fe-arch-240-2026-12-04.log`, `raw/04-old-pairing-fail-5b649fe-arch-240-2026-12-04.log`);
- the launcher-form stub start with its own count line (gate exit **0**), the header refusal (exit **2**), and both launcher refusals (exit **1**) at `task/209-union-list-not-gate-input @ eee9aad` — a branch that was **not** an ancestor of `ros2_dev` when I checked (`git merge-base --is-ancestor eee9aad ros2_dev` → NO), which is why every clause on this page names the tree it holds on (`raw/05-union-refused-gate-eee9aad-arch-240-2026-12-04.log`, `raw/06-launcher-refusals-eee9aad-arch-240-2026-12-04.log`, `raw/07-sim-green-launcher-eee9aad-arch-240-2026-12-04.log`).

**Not re-run by this pass:** the product-form start (it needs the build; its two markers stay quoted at `e4ece25`, branch `ros2_dev`, the tip their transcripts were run at), the `colcon test` pair, arm64. By this page's own bar — a command verified only by the person who wrote the sentence about it is not verified — the rewritten blocks are verified by their current editor and **still wait for a stranger's cold pass**: QA's task-213 pass covered the pre-change text, not the launcher form. The SHAs this page cites — `e846077`, `1c00501`, `e3f4ddb` (on `task/204-agents-wave1`, reachable from `ros2_dev`), `e4ece25`, `542ad10` (on `ros2_dev`) — were re-checked reachable on 2026-12-04 with `git branch --contains`; none is orphaned.


**task-245 addendum (arch-245, architect, 2026-12-04):** the product-start, install-probe and gate
passages were rewritten on a branch cut from `ros2_dev @ bf1a47d` (forge-confirmed at run time by
anonymous-HTTPS `git ls-remote`: `bf1a47dfadf8d82ce6b93dd987cba5f839658241`), markdown only, one file.
The defect being fixed is verifiability, not fact. QA ran this page cold at `ros2_dev @ 863d133` and
**every claim passed** — 39 command lines, 25 quoted lines matched byte-for-byte, 0 unmatched
(`team/epic/epic-1-ros2/acceptance/task-242/run.md`) — and a stranger still could not reproduce the
quotes from the page's own text: the gates block printed the launcher form and commented it `# exit 0`,
while copied verbatim at that tip it exits **1** with `FAIL — 14 of 15`, and the green came from a
`stub_node.py --from-manifest` start the page mentioned only in prose. A page whose quotes cannot be
reproduced from its own text is not verifiable by a stranger, which is the whole reason it exists. That
pass is corroboration that the numbers were real; it is not the source of any number or marker here.

What I ran myself, each case in a fresh container from image id
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc`, `--platform linux/amd64`,
`docker run --rm` + bind mount of my own worktree (`wt-245`, branch
`task/245-launch-page-copyable-blocks`, cut from the tip above) — transcripts in
`team/epic/epic-1-ros2/artifacts/task-245/raw/`:
- the runner at `bf1a47d`: `BRANCH CHECK PASSED: 9 steps, every one exit 0.`, step 6 `Summary: 9 packages finished [2min 33s]` cold in a fresh tree, `colcon=/usr/bin/colcon` — a real build, not the stub (`raw/09-…`);
- the install probes at `bf1a47d`, the recursive count **27** and `grep -rn move_base_flex install/` = **47** included (`raw/10-…`);
- the product start as this page used to print it: exit **1**, `MissingEnvironment: OM_USE_RELATIVE_POSITION`, no process started, 505 ms (`raw/11-…`);
- the product start under the env contract: sim variant exit **1**, marker `joy`, six processes spawned, both product nodes aborting rcl init on the deployed ROS 1 parameter files at exit **−6** (`raw/12-…`); hardware variant exit **1**, marker `mower_comms`, zero processes (`raw/13-…`);
- the same start with the repo-side wraps overlaid on those two files: parse-abort count **0**, both nodes past init, the same `joy` marker, teardown deaths whose signal is **not stable across runs** — `-11` in one run, `-6` in the next (`raw/15-…`, `raw/16-…run1`, `raw/16-…run2`, `raw/17-…`);
- the client-call window: four subscribe attempts, **0** answers, node-side span **0.32–0.34 s** from the launch log's own stamps (`raw/14-…`, `raw/16-…`);
- the four gates, the fifth gate, the `stub_node.py` green, the launcher-form FAIL, the no-graph control and the union refusal, all at `bf1a47d` (`raw/18-…`–`raw/22-…`);
- the marker refusal, both launcher refusals and the launcher green at `eee9aad`, taken in a scratch copy (`git archive eee9aad | tar -x -C <dir>`), never by switching a branch in a worktree someone else owns (`raw/06-…`, `raw/07-…`).

**The trick that made the re-run cheap, and its limit.** `git diff --name-only 5b649fe bf1a47d --
src/open_mower/launch/tools src/open_mower/launch/ros2` prints exactly one path — `deployed_params_check.py`,
added by task-244 — so every instrument these blocks quote is byte-identical at `5b649fe`, `d7ca4b7`,
`863d133` and `bf1a47d`. That is what lets a claim be **re-run** at a new tip instead of re-derived from
an old one. It is not a licence to skip the run: every quote above was re-run at the tip it names.

**What I inherited and did not touch:** dev-244's fifth-gate block (its planted-red and could-not-ask
paths are their runs, labelled as such — I re-ran only the green), dev-223's
`get_share_file_path_from_package` paragraph, and every `e4ece25` / `5b649fe` / `653e66c` / `eee9aad`
quote that keeps its own tree. **Not re-run by this pass:** the `colcon test` pair, arm64, the fifth
gate's planted-red and could-not-ask paths, and dev-223's `653e66c` install-probe run — its 8-step
runner line stays true at `653e66c`, where it was measured. By this page's own bar these blocks are
verified by their current editor and **still wait for a stranger's cold pass**: QA's task-242 pass
covered the page *before* this rewrite, and its own near-miss — starting `stub_node.py --from-manifest`
where the page printed the launcher — is exactly why the commands now sit beside their quotes.

The SHAs this page cites — `e846077`, `1c00501`, `e3f4ddb`, `e4ece25`, `542ad10`, `5b649fe`, `d7ca4b7`,
`653e66c`, `863d133`, `9f18765`, `7dc93a3`, `bf1a47d` — are all ancestors of `ros2_dev`
(`git merge-base --is-ancestor`, 2026-12-04); `eee9aad` is **not**, and every clause that holds on it
says so. Build output (`build 213M`, `install 81M`, `log 1.5M`) and the scratch trees were removed
through a root container. `df /`: **3.7 G free** when the worktree was cut, **3.4 G** at the build's
peak, **3.8 G** after cleanup — the after figure is the one that describes the state the host was left
in, and it moves because other sessions are working on the same disk. No containers left behind; the
owner's `striga-container/` files and `mower_params/` were read, never written.

**task-250 addendum (arch-250, architect, 2026-12-04):** six quoted spans on this page, at five
places, were re-anchored to what the transcripts they name actually print — markdown only, at
`ros2_dev @ df367c4` (branch `ros2_dev`; the tip read from the forge over anonymous HTTPS
`git ls-remote --heads` at run time, not taken from any task text). the documentation quote checker (then `tools/quote_gate.py`, retired by task-256 — the pages it
policed are being rewritten to a form that carries no quoted run output) reported
all six as fabricated quotes, and in every case the evidence exists and the page was mis-quoting
it: the simulation-start marker carried a three-space indent the transcript line does not have; a
sentence about the launch lifetime sat in the position the gate reads as a proving comment; the two
union-graph warnings were abbreviated with an ellipsis, which matches no log line; the marker-grep
block quoted a sentence where the log prints the answer and the recorded return code; and the
union-refusal block paraphrased a line the refusal message itself prints. Five spans now carry the
instrument's own line byte for byte; the sixth — the lifetime sentence — is prose, because it always
was prose. The hardware-variant marker was de-indented the same way although the gate did not flag
it, so the two markers quote alike. No citation was dropped, no quote was deleted to make a failure
disappear, and no run was repeated: each restored line was found in the log this page already names.
Gate transcripts before and after: `team/epic/epic-1-ros2/artifacts/task-250/raw/`. **Not re-run by
this pass:** anything — the fixes are text-only, and the runs behind the quotes are the ones already
named beside them.
