# src/open_mower/launch/ — agent guide

The launch tree: the product-form start, its two variants, and the gates that read the launch tree and
the live ROS graph. Every switch, every variable, and what each one costs: [README.md](README.md).
The container form is owned by [../../../docker/AGENTS.md](../../../docker/AGENTS.md); the build that
produces the workspace overlay by [../../../AGENTS.md](../../../AGENTS.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log.

## The product-form start — red on this branch, and that is the point

**Start the product through the package, never by file path.** `ros2 launch open_mower
open_mower.launch.py` proves the package resolves; a path start proves only that one file parses. The
workspace overlay must be sourced first — the image entrypoint sources `/opt/ros/jazzy` only, and a
start that cannot resolve `open_mower` is a harness fault, not a tree fact.

**The environment is part of the command, so it is printed as part of it.**
`launch/ros2/open_mower.launch.py` reads its configuration through `om_env.required(...)`, which
reproduces roslaunch's `$(env NAME)`: an unset name raises before any process starts, deliberately —
a mower that boots on a default here is a mower configured wrong. The pinned record of which names are
`required`, `defaulted` or `optional` is `OM_ENV_NAMES.txt`, which lives in the harness area at
`team/tools/launch/` (it is the input of `env_parity.py`, an instrument CI does not invoke), and
`launch/README.md` owns the env matrix — it is not repeated here, and a second copy of that table in
this repository is a known twice-seen failure mode.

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
# exit 1 on this branch — both variants. The marker is the line that carries the verdict:
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package '<name>' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
```

**`ros2 launch`'s exit code is never the verdict** — both variants exit **1**, and the code carries no
information the marker does not. **The marker names the first package the graph cannot resolve, and it
is a property of the commit and the parameter mount it was produced under, not of the epic.** Record
the tree — and the mount — beside the marker every time you quote it. The simulation variant spawns
some processes before it aborts; the hardware variant dies at resolution with zero processes. Which
packages spawn, and which name the marker carries, changes every time a package is ported: re-run the
command and re-quote from your own run rather than repeating anyone's marker.

- **`--env-file` does not strip quotes**, so `OM_BODY` and `OM_GAMEPAD` are re-declared with `-e`
  after it — last value wins — or a quoted value arrives as a path component that does not exist.
- **The owner's env file is read, never edited; `mower_params/` is mounted `:ro`**; `ROS_HOME` and
  `RECORDINGS_PATH` stay inside the container (TEAM.md §4.5).
- **`cd /ws` is not decoration.** The image's shell starts at `/`; `source install/setup.bash` from
  `/` fails, and a start that cannot resolve `open_mower` looks exactly like the red above while
  naming a different package.
- The variant switches this tree reads: `OM_HW_SIMULATION` (simulation vs hardware),
  `OM_TELEOP_ENABLED`, and `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`} — the last one
  selects an include file by name, so a typo is a hard error, not a default.

## What the package installs — and the probe that proves it

`../CMakeLists.txt` installs `launch params rviz config` into `share/open_mower`. It excludes `tools/`
(test scaffolding) and every `*.launch`: the ROS 1 roslaunch tree is not product on this branch and
must not be reachable by a start command. `ros2 launch <pkg> <name>` matches file names **exactly**,
over the whole share directory, with no extension appended. The ROS 1 tree is still in the source tree
as the migration reference [README.md](README.md) is transcribed from; it is simply not installed.

```bash
cd /ws                                     # the image's shell starts at /
source install/setup.bash
find install/share/open_mower -name '*.launch' -print
# exit 0, no output — no ROS 1 roslaunch file from this package is installed.
find install/share/open_mower/launch -type f | wc -l
# exit 0 — the recursive count of everything this package installs under share/open_mower/launch.
# Print the command with the number; do not carry the number.
```

**Two probe forms that lie.** The install-wide `find install -name '*.launch'` is **not** this
package's probe: it returns a second package's ROS 1 file (`mower_simulation`'s
`_mower_simulation.launch`), which has its own install rule and its own task. And the glob
`'_move_base.launch*'` matches the **ROS 2** file `launch/ros2/include/_move_base.launch.py`, which
is installed and should be. Use the exact name.

## The launch-side gates

Two instruments live in `launch/tools/`, so they are owned **here**, not by
[../../../tools/AGENTS.md](../../../tools/AGENTS.md): `dep_crosscheck.py` (runner step 8) and
`deployed_params_check.py` (runner step 9), plus the pinned node lists they read. Run them from the
**repository root inside the container, `/ws`** — the image's shell starts at `/`, and from there
`python3` cannot open the file and exits **2**, the instruments' own *"could not ask"* code, for a
non-defect.

```bash
cd /ws
python3 -B src/open_mower/launch/tools/dep_crosscheck.py
# exit 0. proving line:
# VERDICT: PASS — every difference between the three statements is explained
# The line above it names what was examined — read the counts, they are part of the proof and they
# move when the pinned lists are regenerated:
# DEP CROSS-CHECK: examined L=<n> E=<n> P=<n> ; differences <n> (explained <n>, unexplained 0, stale allow-list 0)
# A stale allow-list entry is a failure, not a comment: an entry that explains nothing is a
# statement about the tree that has stopped being true.

python3 -B src/open_mower/launch/tools/deployed_params_check.py --deployed /data/mower_params
# exit 0. proving line (the wrap count is the directory's — read it from the run):
# VERDICT: PASS — <n> wraps examined, every recorded Source sha256 equals the deployed file's current sha256.
# The examined count prints before any verdict in every path. The exit split is the siblings':
# 0 pass · 1 the answer is no · 2 could not ask — a missing or EMPTY --deployed directory and a
# wrap with its `Source sha256:` header deleted all exit 2; a sha disagreement exits 1 and prints
# BOTH hashes. It checks one claim per wrap in `src/open_mower/params/deployed/`: the recorded
# `Source sha256:` equals the sha256 of the same-named deployed file. It says nothing about whether
# the wrap's *content* is a correct value-preserving wrap, and nothing about whether the launch
# tree should read the deployed directory at all. The ro-mount of the deployed directory is a
# requirement of the runner invocation and is owned by the root runner block — see
# [../../../AGENTS.md](../../../AGENTS.md).
```

## The graph instruments — they live in the harness, not in this repository

`expected_nodes.py`, `env_parity.py` and `ready_gate.py` are instruments nothing in CI invokes, so
they live at `team/tools/launch/`, **outside the product repository** (`TEAM.md` §5 rule 19). Mount
it alongside the tree (`-v "$WS/team":/team`) and run them against it; `ready_gate.py` imports
`gate_manifest.py` from the tree, because that file is a runner dependency and stays. Their
`stub_node.py` / `stub_graph.launch.py` partners were **deleted**: standing up a graph is test
scaffolding, and test scaffolding does not ship in the product tree.

```bash
cd /ws
python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant simulation \
    --env-file /data/striga.env
# exit 0. proving line, printed on stderr — the count is the instrument's, not the page's:
# # distinct node names: <N> ; rows: <N> ; duplicated names: none
# Read <N> from the run. It moves with the tree and with the environment; the page that pins it
# goes false the next time a guard or a port lands.

python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant hardware
# exit 2 — the bare hardware variant is REFUSED, not silently short:
# MISSING INCLUDE: 1 — the evaluated graph is missing a whole branch, so this list must not be used as a gate input.
#    variant hardware: _comms.launch.py includes '_False.launch.py', which does not exist (rendered: /ws/src/open_mower/launch/ros2/include/_False.launch.py)
# The generator's synthetic stand-in for the hard-required `OM_DRIVE_ESC_TYPE` renders a file name
# no include answers; a computed include whose file is missing is a named refusal, never a silent
# skip. Pass the deployment's environment with `--env-file` (mounted read-only) and the variant
# evaluates green.
```

**`--env-file` is not optional for a deployment-shaped list.** The lists are the graph the *mower*
starts; generated against the generator's synthetic defaults they describe a graph the deployment
does not start. Precedence, lowest to highest: the generator's synthetic defaults < the inherited
process environment < `--env-file` < the variant switch < `--env`. The header of every generated list
prints where each name's value came from — read it before trusting the list.

**Both variant lists are DERIVED artifacts: a hand-edited list stops being a check.** Any change
under `launch/ros2/**` is not done until the generator has run and the lists have been regenerated
(redirect its stdout into the files; `--evaluate` itself writes nothing). The lists stay in
`launch/tools/` because runner step 8 reads them. The union file `EXPECTED_NODES.txt` is a review
aid: it carries the `# NOT A GATE INPUT` marker, and `ready_gate.py` refuses it by that marker before
asking the graph anything:

```bash
python3 -B /team/tools/launch/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.txt
# exit 2 — a manifest error, not a verdict:
# MANIFEST ERROR: src/open_mower/launch/tools/EXPECTED_NODES.txt carries the header `NOT A GATE INPUT` — it is the union of the two mutually exclusive variants, a review aid, not a gate input.
```

```bash
python3 -B /team/tools/launch/env_parity.py check \
    src/open_mower/launch src/open_mower/launch/ros2 /team/tools/launch/OM_ENV_NAMES.txt
# exit 0. proving line (the difference count is the instrument's — read it from the run):
# VERDICT: PASS — same name set, 0 renamed, 0 dropped. <n> kind-set difference(s) listed; 0 of them change whether a name is hard-required, and those are the ones to read.
```

`--stubs` on the readiness gate is not decoration — it is what makes the verdict say it was measured
against test instruments. With the stubs deleted, the gate has no way to produce a green at this tip:
its green was always a green **against stubs**, and it proves nothing about the product graph, which
does not come up yet.

## What this page does not cover

- **The start is red, and nothing here makes it green.** A red gate on a known-red tree is honest; a
  page that quietly omits the red is how the next agent mistakes someone else's known failure for
  their own.
- **`dep_crosscheck.py` cross-checks three statements of the package graph** — the launch tree, the
  manifests' `exec_depend`s, and the pinned node lists. It says nothing about the container image,
  the recipe, or whether a node actually runs.
- **`env_parity.py` compares name sets and kinds between the two launch trees.** It does not check
  that any name has a *value*, and it does not run anything.
- **`expected_nodes.py` derives its list by executing the launch definition**, not by observing a
  live graph; the `publishes=` column is read from source, not observed. The bag recorder
  (`rosbag_record_diag`, started by `_record.launch.py` through `ExecuteProcess`) is a process, not a
  node, and has no row — the list header says so.
- **Lifecycle state is not node presence.** A `LifecycleNode` whose plugin cannot load sits
  `inactive [2]` with its process running; the gate lists assert node names and publishers, not
  lifecycle state. Read state from `/…/get_state` or the node's log — never from `ros2 lifecycle
  get`, which is unstable on these nodes.
