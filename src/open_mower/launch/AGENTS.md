# src/open_mower/launch/ — agent guide

The launch tree: the product-form start, its two variants, and the gates that read the launch tree and
the live ROS graph. Every switch, every variable, and what each one costs: [README.md](README.md).
The container form is owned by [../../../docker/AGENTS.md](../../../docker/AGENTS.md); the build that
produces the workspace overlay by [../../../AGENTS.md](../../../AGENTS.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log.

## Which environment a ROS 2 run reads — and which one this branch refuses

Two files sit outside this repository, in the two sibling owner directories, and this branch can
read only one of them. **Three nouns, three different things, and this page never swaps them: "the
owner's file" is `striga-container/striga.env`; "the corrected copy" is
`striga-container-ros2/striga-ros2.env`; "the deployed machine" is the mower in the field — not
either file.**

| file | the page calls it | what it is | what a ROS 2 run on this branch does with it |
|---|---|---|---|
| `striga-container/striga.env` | **the owner's file** | what the deployed machine loads, and the record of what the values **are** | refuses it, by name, before any process starts |
| `striga-container-ros2/striga-ros2.env` | **the corrected copy** | a **derived** copy of the owner's file: every value unchanged, three *spellings* fixed | the file every ROS 2 command on this page names |

The copy changes spelling, not values: an inline comment is moved onto its own line, so
`OM_BATTERY_EMPTY_VOLTAGE=40 #2.5*16` arrives as `40` with `#2.5*16` kept as a comment line above it
(seven battery and charger voltages are written that way); surrounding double quotes are dropped;
booleans are spelled lower case. Both files are **host files owned outside this tree, read and never
edited**, so they are not versioned here — check the copy exists before a run:

```bash
# host shell; $WS is the docker-daemon view of the workspace (TEAM.md §1.1)
export WS=/home/andy/Projects/dsh/dsh-workspace/striga
test -f "$WS/striga-container-ros2/striga-ros2.env" && echo corrected-env-present
# exit 0 and one line. A missing copy is a precondition failure, not a tree defect: stop and say so.
```

**The copy is derived, and it stays derived — that is a duty, not a footnote.** Nothing in this
repository produces it: making it is a manual act on the host, done *from* the owner's file. So when a
value changes for the deployed machine, the corrected copy has to be re-made from the owner's file
before it is trustworthy again — a drifted copy is the last way for a derived file to become the
authority on what a value is, with nobody having decided that. Two rules follow: **if a claim depends on
what a value *is*, the owner's file is what you read**, and if a copy and its owner's file disagree on a
value, that is a defect to report, not a choice of which to believe.

**Why the owner's file cannot be used on this branch:** the launch converts the environment's text
into the type each node declared — `om_env.floating`, `om_env.integer`, through `om_env.required` —
**while the launch description is being built, before a single process starts.** A value with a
comment glued into it is not a number, so it is refused by name rather than handed to a node. The
refusal line is the marker of this failure — **truncated here, marked as truncated**:

```
om_env.UnparsableValue: parameter battery_empty_voltage = '40 #2.5*16' does not parse as DOUBLE. …
```

The instrument keeps writing **on that same line** (it goes on to say why it stops there and ends `Fix
the value, not the launch.`). Quote the whole line from your own run when you report one.

**Quoting is a separate hazard, and it splits in two — keep both halves.** The owner's file wraps several
values in double quotes. **Most** of those names are read through `om_env.optional` /
`om_env.defaulted`, where nothing refuses and the quotes arrive as part of the value:
`external_mqtt_port` reaches the node as `"11883"`, exactly as `launch/open_mower.launch.py` says by
its own comment. **Two are not read that way:** `OM_BODY` is recorded `required` and `OM_GAMEPAD`
`defaulted|required` in the pinned name record, and both are reached through `om_env.required(...)` in
the include files — and `required` refuses a quoted value. **That is why the start block re-declares
those two with `-e`: the re-declarations are what make that line safe if it is ever pointed at the
owner's file.** What was measured here is narrower: on a tree with no built overlay neither refusal was
reached, because the start stops earlier, at package resolution — so the quoted-value refusal is a code
path this page names and does **not** claim to have observed. What stops the start under the owner's file
is the commented numbers, nothing else.

**Two different reds, and the difference is the finding.** A start that carries a `package '<name>'
not found` marker got through the parameters and stopped at resolution. A start that never prints
that marker — and starts nothing — stopped at a parameter refusal. Name which one you are looking at;
`exit 1` looks the same from the outside and describes two different trees.

**The distinction, kept honest:** the owner's file is not wrong and nothing here asks for it to
change. It is what the deployed machine loads, in that spelling, and the ROS 1 line reads it
without complaint — the same seven commented values sit in the copy the OS image stages
(`striga-os_rpi-gen`, `stage-striga/40-striga/files/home_ros/striga.env`), which is the deployed
machine's own answer, not an accident of this host. The corrected copy exists because *this* branch's
launch tree types what it reads. Re-shaping the file on a machine is the owner's decision about data on
that machine; it is not something this branch can make and no command on this page does.

## The product-form start — red on this branch, and that is the point

**Start the product through the package, never by file path.** `ros2 launch open_mower
open_mower.launch.py` proves the package resolves; a path start proves only that one file parses. The
workspace overlay must be sourced first — the image entrypoint sources `/opt/ros/jazzy` only, and a
start that cannot resolve `open_mower` is a harness fault, not a tree fact.

**The environment is part of the command, so it is printed as part of it.**
`launch/open_mower.launch.py` reads its configuration through `om_env.required(...)`, which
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
    --env-file "$WS/striga-container-ros2/striga-ros2.env" \
    -e OM_BODY=STRIGA -e OM_GAMEPAD=xbox_bt \
    -e OM_HW_SIMULATION=True -e OM_ENABLE_RECORDING=False \
    -e ROS_DOMAIN_ID=45 -e PARAMS_PATH=/data/mower_params \
    -e OM_EXT_COMMS_PARAMS=comms_params-ros2.yaml -e OM_EXT_LOCALIZATION=localization-ros2.yaml \
    -e RECORDINGS_PATH=/tmp/recordings -e ROS_HOME=/tmp/ros \
    -v "$WS/wt-<id>":/ws \
    -v "$WS/striga-container-ros2/mower_params-ros2:/data/mower_params:ro" \
    <image-ref> \
    bash -lc 'cd /ws && source install/setup.bash && ros2 launch open_mower open_mower.launch.py'
# exit 1 on this branch — both variants, once the parameters parse. The marker is the line that
# carries the verdict, and it names a PACKAGE, not a parameter:
# [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package '<name>' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
# If the marker names a parameter instead — `parameter <name> = '<value>' does not parse as …` —
# the file being read is the owner's file, not the corrected copy.
```

**`ros2 launch`'s exit code is never the verdict** — both variants exit **1**, and the code carries no
information the marker does not. **The marker names the first package the graph cannot resolve, and it
is a property of the commit and the parameter mount it was produced under, not of the epic.** Record
the tree — and the mount — beside the marker every time you quote it. The simulation variant spawns
some processes before it aborts; the hardware variant dies at resolution with zero processes. Which
packages spawn, and which name the marker carries, changes every time a package is ported: re-run the
command and re-quote from your own run rather than repeating anyone's marker.

- **The env copy and the parameter copies move together.** `PARAMS_PATH` is joined with
  `OM_EXT_COMMS_PARAMS` / `OM_EXT_LOCALIZATION` and the result is handed to nodes as a
  `--params-file`; the converted copies carry `-ros2` in their file names while the corrected copy's
  *values* still name the originals, so a mount of one without the matching `-e` names asks each node
  for a file that is not there. **The converted set is partial by design: it wraps the `OM_EXT_*` files
  and covers neither `hoverboard.yaml` nor the gamepad files** — a variant that reads one of those needs
  its own answer, and saying so is better than a mount that quietly omits it.
- **`--env-file` does not strip quotes.** The corrected copy carries none, so the
  `-e OM_BODY` / `-e OM_GAMEPAD` re-declarations on that line are a **guard, not the fix**: they stop
  that line failing a *second* time if the file is ever swapped for the owner's file, whose values for
  those two names are quoted and whose names are the two the pinned name record marks
  `required` / `defaulted|required`, read through `om_env.required(...)` in
  `include/_comms_sim.launch.py` and `include/_teleop.launch.py`. **They do not make the owner's file
  usable** — the commented numbers stop it first — and the quoted-value refusal was **not observed
  here**: on a tree with no built overlay the start stops earlier, at package resolution, so those
  includes are never reached.
- **The owner's env files — original and copy — are read, never edited; the parameter directories are
  mounted `:ro`**; `ROS_HOME` and `RECORDINGS_PATH` stay inside the container (TEAM.md §4.5).
- **`cd /ws` is not decoration.** The image's shell starts at `/`; `source install/setup.bash` from
  `/` fails, and a start that cannot resolve `open_mower` looks exactly like the red above while
  naming a different package.
- The variant switches this tree reads: `OM_HW_SIMULATION` (simulation vs hardware),
  `OM_TELEOP_ENABLED`, and `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`} — the last one
  selects an include file by name, so a typo is a hard error, not a default.

## What the package installs — and the probe that proves it

`../CMakeLists.txt` installs `launch params rviz config` into `share/open_mower`. It excludes any
`tools/` directory and every `*.launch`: the exclusion kept the launch-side instruments out of the
install prefix while they were still in the tree (they never rode into it — which is why moving them
out of the repository changes nothing a running product sees), and the pattern stays as a guard so a
future `launch/tools/` cannot ride in quietly; the ROS 1 roslaunch tree is not product on this branch
and must not be reachable by a start command. `ros2 launch <pkg> <name>` matches file names **exactly**,
over the whole share directory, with no extension appended. **Era note (task-83, 2026-12-10): the ROS 1
tree in the source tree is no longer whole — 20 of its 24 files are deleted per the README removal
ledger; the four surviving hold XMLs (`include/_gps`, `_odrive_can4x4`, `_hoverboard4x4`,
`_ntrip_client`) are behavioural specs awaiting their blockers, and the `*.launch` exclusion is exactly
what keeps even those out of the start command's reach. The whole tree remains readable at the era
referent `git show 27eb49254a6a:src/open_mower/launch/…`; [README.md](README.md) owns the transcription.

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
`'_move_base.launch*'` matches the **ROS 2** file `launch/include/_move_base.launch.py`, which
is installed and should be. Use the exact name.

## The launch-side gates — the gates are real, the instruments left the building

**What changed on 2026-12-16 (owner ruling, board task-144), and what did not:** the launch-side
gates themselves still gate this tree — the dependency cross-check, the two pinned variant lists and
the union review aid. What moved is where they live: they are no longer in this repository.
`launch/tools/` is gone; `dep_crosscheck.py`, `gate_manifest.py` and the three pinned lists now sit
at `team/epic/epic-1-ros2/tools/` (backticked deliberately: `team/` is outside the git worktree, so
this is a team reference, not a link — the link checker resolves it from the workspace root). The
cross-check was `docker/branch-check.sh` step 11 until that commit (and the config census pair was
steps 3 and 4 until 2026-12-21, board task-150, same ruling shape — `team/epic/epic-1-ros2/tools/`
holds both families now); the runner prints its own step count and this page carries none, and
the cross-check is a **team-side round gate** instead, run by the round driver against the worktree.
This page still owns the *command* — the what and the exit-code reading — even though the script it
names is no longer shipped here. It is not owned by
[../../../tools/AGENTS.md](../../../tools/AGENTS.md), which counts only the tree-side instruments.

```bash
# host shell — stdlib python3, no ROS, no container needed
python3 -B team/epic/epic-1-ros2/tools/dep_crosscheck.py "$PWD/wt-<id>"
# exit 0. proving line:
# VERDICT: PASS — every difference between the three statements is explained
# The line above it names what was examined — read the counts, they are part of the proof and they
# move when the pinned lists are regenerated:
# DEP CROSS-CHECK: examined L=<n> E=<n> P=<n> ; differences <n> (explained <n>, unexplained 0, stale allow-list 0)
# A stale allow-list entry is a failure, not a comment: an entry that explains nothing is a
# statement about the tree that has stopped being true.
```

**The worktree under check is a required argument, and the cwd no longer matters.** That is the
interface cost of the move: while the script lived in the tree it could infer the root from its own
location, and the old failure mode was a wrong cwd (exit **2**, `can't open file '//…'`). Now a
missing or wrong argument exits **2** the same way — `CHECKER ERROR: no repository root given`, or
`input missing: …` — which is the instrument refusing to answer about a tree nobody pointed at, not
a defect. Run it from anywhere. (In a container, mount the team directory alongside the tree and pass
the tree: `-v "$WS/team":/team` then `python3 -B /team/epic/epic-1-ros2/tools/dep_crosscheck.py /ws`.)
Pinned-list custody: `SHA256SUMS` beside them, verified every round; the era history of all five
files is `git show 83354e8:src/open_mower/launch/tools/<file>`.

## The graph instruments — they live in the harness, not in this repository

`expected_nodes.py`, `env_parity.py` and `ready_gate.py` are instruments nothing in CI invokes, so
they live at `team/tools/launch/`, **outside the product repository** (`TEAM.md` §5 rule 19). Mount
it alongside the tree (`-v "$WS/team":/team`) and run them against it; `ready_gate.py` imports
`gate_manifest.py` from **the directory of the `--manifest` path it is given**, so once the lists
live in the epic that import follows them with no edit on either side — that is why `gate_manifest.py`
moved with the lists rather than staying behind. Their
`stub_node.py` / `stub_graph.launch.py` partners were **deleted**: standing up a graph is test
scaffolding, and test scaffolding does not ship in the product tree.

```bash
cd /ws
# The env file is mounted read-only AND under its own name. The header of every generated list prints
# the basename it read, so mounting the corrected copy at /data/striga.env makes the artifact name a
# file nobody read — the header is evidence, and it has to be true.
python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch open_mower.launch.py --variant simulation \
    --env-file /data/striga-ros2.env
# exit 0. proving line, printed on stderr — the count is the instrument's, not the page's:
# # distinct node names: <N> ; rows: <N> ; duplicated names: none
# Read <N> from the run. It moves with the tree and with the environment; the page that pins it
# goes false the next time a guard or a port lands.

python3 -B /team/tools/launch/expected_nodes.py --evaluate \
    src/open_mower/launch open_mower.launch.py --variant hardware \
    --env-file /data/striga-ros2.env
# exit 0 — the hardware variant needs a real environment just as much as the simulation one, not the
# generator's defaults: `include/_comms.launch.py` computes an include file name from
# OM_DRIVE_ESC_TYPE, and the map service's datum trio is read as numbers. Same proving line; the count
# is the variant's.
```

**Pointed at the owner's file, this command produces no list at all** — the launch refuses
`battery_empty_voltage = '40 #2.5*16'` (the same refusal line quoted above, same truncation) while its
description is being built, the generator dies with that traceback and exits **1**, and zero rows are
printed. A generator run that prints no rows is not a short list; it is a list that was never made. Do
not redirect its stdout over a pinned list in that state.

**The no-`--env-file` route is not a smaller version of the same question — it is a broken one.** Run
the generator with no env file **in a container that carries no deployment names of its own** and it
dies inside the launch build on the generator's *own* stand-in for
a hard-required name: the stand-in behind `OM_DATUM_LAT` is a boolean spelling, and
`om_env.floating` refuses it —
`om_env.UnparsableValue: parameter datum_lat = 'False' does not parse as DOUBLE …`,
again **truncated, the instrument continues on that line**, exit **1** by traceback, not through the
generator's `MISSING INCLUDE` refusal path, and no rows. The
`MISSING INCLUDE` behaviour is real for a computed include whose file is absent, but a run with no env
file no longer reaches it. If you want an answer about a variant, pass the corrected copy.
**Reproduce the condition, not just the flag:** start the container with `--env-file` and leave the
generator's own flag off, and the same command exits **0** — the container's inherited environment fills
the tier below `--env-file` (see the precedence list below), so the run answers a different question.

**`--env-file` is not optional if the list is meant to describe the mower.** The lists are the graph the
*mower* starts; generated against the generator's synthetic defaults they describe a graph no machine
starts. The file that gives a list the mower's shape is the corrected copy — the owner's file holds the
same values but this branch refuses to read it.
Precedence, lowest to highest: the generator's synthetic defaults < the inherited
process environment < `--env-file` < the variant switch < `--env`. The header of every generated list
prints where each name's value came from — read it before trusting the list.

**Both variant lists are DERIVED artifacts: a hand-edited list stops being a check.** Any change
under `launch/**` (a `*.launch.py` or a surviving `*.launch`) is not done until the generator has run and the lists have been regenerated
(redirect its stdout into the files; `--evaluate` itself writes nothing). The lists live with the
cross-check that reads them, at `team/epic/epic-1-ros2/tools/` — moved out of `launch/tools/` by the
owner ruling of 2026-12-16 (board task-144), which is why regenerating them is a team-side act and
their integrity is the `SHA256SUMS` manifest beside them, not a git blob. The union file
`EXPECTED_NODES.txt` is a review
aid: it carries the `# NOT A GATE INPUT` marker, and `ready_gate.py` refuses it by that marker before
asking the graph anything:

```bash
python3 -B /team/tools/launch/ready_gate.py \
    --manifest /team/epic/epic-1-ros2/tools/EXPECTED_NODES.txt
# exit 2 — a manifest error, not a verdict:
# MANIFEST ERROR: /team/epic/epic-1-ros2/tools/EXPECTED_NODES.txt carries the header `NOT A GATE INPUT` — it is the union of the two mutually exclusive variants, a review aid, not a gate input.
```

```bash
python3 -B /team/tools/launch/env_parity.py check \
    src/open_mower/launch src/open_mower/launch /team/tools/launch/OM_ENV_NAMES.txt --frozen-record
# exit 0. proving line (both counts are the instrument's — read them from the run, they move with
# the tree; a literal number here goes false before the next merge does):
# VERDICT: PASS — same name set, 0 renamed, 0 dropped. <n> kind-set difference(s) listed; <n> of them change whether a name is hard-required, and those are the ones to read. FROZEN-RECORD era: <n> era-frozen names stayed read by the ROS 2 tree; surviving XMLs read nothing outside the contract.
# FROZEN-RECORD is the post-task-83 form: 20 of the 24 ROS 1 XMLs are deleted per the ledger in
# README.md, so the pinned record IS the contract; the first positional is the directory of the
# FOUR SURVIVING XMLs (the two positional dirs are the same launch/ dir — the scan separates
# `*.launch` from `*.launch.py`). Running the OLD form (no `--frozen-record`) against the
# post-removal tree FAILS by design — that is the era rationale; the old form stays correct
# against `git archive` of the removal commit.
# The record argument is NOT optional and the tool opens it (task-86, LAUNCH-PARITY F12): the
# first line it prints names the file and what it contains
# (`pinned record: … (104 XML-derived names, 1 sanctioned ROS-2-only)  [FROZEN-RECORD era: …]`).
# Three exits, three meanings:
#   0 — the ROS 2 tree matches the record; surviving XMLs read nothing the record lacks.
#   1 — the ROS 2 tree moved (`DROPPED`/`ADDED` non-empty), a SURVIVING XML reads a name the
#       record lacks, or (old form) the record went stale. A drift is a failure, not a warning:
#       a contract nobody re-reads is a contract nobody keeps.
#   2 — no record argument, an unreadable record, a malformed line, or an EMPTY/missing scanned
#       tree — could not ask (a scan of nothing answers vacuously; since task-83 it refuses).
# A name the ROS 2 tree reads that the record never had FAILS as `ADDED` unless the record carries
# it as a `+` row (a sanctioned addition, which must also have a row in README.md). That is the only
# way an addition can be honest: an unmarked addition is indistinguishable from a rename, and a
# rename is what this instrument exists to catch.
```

`--stubs` on the readiness gate is not decoration — it is what makes the verdict say it was measured
against test instruments. With the stubs deleted, the gate has no way to produce a green at this tip:
its green was always a green **against stubs**, and it proves nothing about the product graph, which
does not come up yet.

## The endpoint pair — a name that crosses a package boundary

**Why the probe lives here:** a name published by one package and consumed by another has to meet on the
**wire** name, and a literal in the source is not evidence that it does. When a name has to be re-derived —
and what to do about a prefix a ROS 1 handle used to supply — is owned by the repository-root agent guide,
[../../../AGENTS.md](../../../AGENTS.md); this page owns the command, because the pair is a property of a
**running** graph and this page owns the start.

**Gate first: show the graph is warm.** A zero from a container that has only just started can be an empty
discovery cache, and a session that reads it as silence spends the next day debugging a topic that was fine.
Ask one name you know is live, and read no zero until it answers:

```bash
# in a probe container on the same user-defined network, and the same ROS_DOMAIN_ID, as the graph
timeout 15 ros2 topic hz --window 5 <a name known to be live>
# exit 124 — and 124 is not the verdict in either direction: `timeout` returns it both for a name
# that was publishing steadily and for a name publishing nothing at all. The verdict is the count of
# `average rate` lines in the captured output. Measured on a warm product graph (2026-12-07, the
# artifact named at the end of this section): its control, `/mower/status`, printed 13 such lines in
# the 15 s window, and the name whose publisher had moved printed 0 — same exit code, opposite answers.
```

**Then read the pair — per name, on both spellings, never from a node list:**

```bash
ros2 topic info -v '<name>' > info_name.txt
# capture to a file and read the file; do not pipe through grep and read the pipeline's status.
# The verdict is in the two count lines:
# Publisher count: 1
# Subscription count: 0
# the other spelling of the same logical name, same run:
# Publisher count: 0
# Subscription count: 1
# and a name no endpoint uses at all prints something else entirely:
# Unknown topic '/joy'
```

**`ros2 topic info`'s own exit code is not the verdict.** It printed all three of the above, and the run that
measured them did not record its code at all — which is the honest way to read a probe whose output, not whose
status, carries the answer. The pass is **one publisher and at least one subscriber on one name**. `pub=1
sub=0` on one spelling with `pub=0 sub=1` on another is a name that exists twice and joins nothing, and that
is exactly what a ported private-handle name leaves behind: the publisher kept the literal, the consumer kept
the old prefix.

**Cross-check what a node actually created** — the wire spelling, not the intended one:

```bash
timeout 30 ros2 node info /xbot_positioning > node_info.txt
# exit 0 — measured for every node probed in that run. The entry under `Publishers:` is the wire name
# the node made, namespace and all:
#     /odom_3d_out: nav_msgs/msg/Odometry
# An endpoint list proves existence, never that the far end chose the same name. The counts decide.
```

**A pair check over no graph is not a check.** With the product-form start above red there is no graph: every
count is zero for the same reason `Unknown topic` prints, and an empty process table is not a result. Either
the graph comes up, or the probe runs against an image that does bring one up — and then name the artifact it
ran against, because the graph a shipped image brings up is not the graph the source tip describes.

Evidence for every line quoted in this section — the warm control, the per-name counts, and the per-node
endpoint lists: `team/epic/epic-1-ros2/artifacts/task-names-census/names-census-2026-12-07.md` and the `live/`
logs beside it. They were measured against a shipped image, not against this source tip; read the artifact's
own ref table for which tree that image carried.

## What this page does not cover

- **The start is red, and nothing here makes it green.** A red gate on a known-red tree is honest; a
  page that quietly omits the red is how the next agent mistakes someone else's known failure for
  their own.
- **`dep_crosscheck.py` cross-checks three statements of the package graph** — the launch tree, the
  manifests' `exec_depend`s, and the pinned node lists. It says nothing about the container image,
  the recipe, or whether a node actually runs.
- **`env_parity.py` compares the ROS 2 launch tree against the pinned name record; in the
  post-task-83 era (`--frozen-record`) the record IS the contract and the surviving XMLs are
  guarded against extending it — the pre-removal "record vs whole XML tree" comparison now runs
  only against an extraction of the era commit.** It does not check that any name has a *value*, and it does not run
  anything.
- **`expected_nodes.py` derives its list by executing the launch definition**, not by observing a
  live graph; the `publishes=` column is read from source, not observed. The bag recorder
  (`rosbag_record_diag`, started by `_record.launch.py` through `ExecuteProcess`) is a process, not a
  node, and has no row — the list header says so.
- **Lifecycle state is not node presence.** A `LifecycleNode` whose plugin cannot load sits
  `inactive [2]` with its process running; the gate lists assert node names and publishers, not
  lifecycle state. Read state from `/…/get_state` or the node's log — never from `ros2 lifecycle
  get`, which is unstable on these nodes.
