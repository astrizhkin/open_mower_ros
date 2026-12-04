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

```bash
cd /ws                                     # the image's shell starts at /, not at the mount
source install/setup.bash
OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py
# exit 1. the marker — the package the launch dies naming — copied from the transcript:
#    [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package 'mbf_costmap_nav' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
# transcript: raw/05-product-start-e4ece25-dev-204-2026-12-03.log

ros2 launch open_mower open_mower.launch.py        # hardware variant: OM_HW_SIMULATION unset, as striga.env ships it
# exit 1. marker:
#    [ERROR] [launch]: Caught exception in launch (see debug for traceback): "package 'mower_comms' not found, searching: ['/ws/install', '/opt/ros/jazzy']"
# transcript: raw/05-product-start-e4ece25-dev-204-2026-12-03.log
```

**`cd /ws` is not decoration here.** The image's shell starts at `/`; `source install/setup.bash`
from `/` fails, and a start that cannot resolve `open_mower` is a harness fault, not a tree fact —
it would look exactly like the red below and name a different package.

**`ros2 launch`'s exit code is never the verdict.** The start is red at `e4ece25` (branch
`ros2_dev` — the tip the transcripts beside the two markers were run at), and the marker is a
property of **that commit**, not of the epic: on a different branch the same command names a
different package. Record the commit with the marker every time you quote it.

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

**Do not score `grep -rn move_base_flex install/` as a pass/fail line:** it printed **47** lines after this
change and is not expected to reach zero — it survives in ROS 2 launch files, in nav2 and
`ftc_local_planner` parameter provenance comments that name the deleted files *as deleted*, in six rviz
configs, and in this package's own two markdown files. The claim the probes above exist to test is
narrower: **no installed file carries a live `file=` / `rosparam` reference to a parameter file this branch
deleted** — measured: 0.

## The launch-side gates

These five live in `launch/tools/`, so they are owned **here**, not by
[../../../tools/AGENTS.md](../../../tools/AGENTS.md). Run them from the **repository root inside the
container, `/ws`** — the image's shell starts at `/`, and from there `python3` cannot open the file
and exits **2**, the instruments' own *"could not ask"* code, for a non-defect.

```bash
cd /ws                                     # the image's shell starts at /
python3 -B src/open_mower/launch/tools/dep_crosscheck.py
# exit 0. proving line:
# VERDICT: PASS — every difference between the three statements is explained
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
# A stale allow-list entry is a failure, not a comment: an entry that explains nothing is a
# statement about the tree that has stopped being true.

python3 -B src/open_mower/launch/tools/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant simulation
# exit 0. proving line:
# # distinct node names: 15 ; rows: 15 ; duplicated names: none
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log
# --variant hardware is the other gate input (`# distinct node names: 19 ; rows: 19 ; duplicated
# names: none`). Both lists are DERIVED artifacts: a hand-edited list stops being a check. Any
# change under launch/ros2/** is not done until this has run and the lists have been regenerated.

python3 -B src/open_mower/launch/tools/env_parity.py check \
    src/open_mower/launch src/open_mower/launch/ros2
# exit 0. proving line:
# VERDICT: PASS — same name set, 0 renamed, 0 dropped. 14 kind-set difference(s) listed; 0 of them change whether a name is hard-required, and those are the ones to read.
# transcript: raw/03-gates-e4ece25-dev-204-2026-12-03.log

ros2 launch src/open_mower/launch/tools/stub_graph.launch.py \
    manifest:=src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt &
sleep 20                                   # the stubs need a moment to register on the graph
python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt --stubs
# exit 0 — but only because the stub graph above was started from the SAME manifest the gate
# reads: `manifest:=` is required and has no default. The launcher names what it started, and
# the "AGAINST STUBS" clause is part of the gate's line, not a footnote:
# [stub_graph] manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt — 15 rows, 15 stub nodes to start (TEST INSTRUMENT, not product nodes)
# VERDICT: PASS — 15 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
# transcript: raw/07-sim-green-launcher-eee9aad-arch-240-2026-12-04.log
# This block is verified at task/209-union-list-not-gate-input @ eee9aad (branch
# task/209-union-list-not-gate-input — not yet an ancestor of ros2_dev). At ros2_dev @
# d7ca4b7 — this page's own tip — the launcher still declares `manifest` and ignores it
# (launch/tools/ is byte-identical between d7ca4b7 and 5b649fe, where the pre-change
# lines below were re-measured); the pre-change stub start that runs green there is
# named in the section below.
```

**The gate refuses the committed union manifest, and that is the instrument working.** At
`task/209-union-list-not-gate-input @ eee9aad` (branch `task/209-union-list-not-gate-input`; not
yet an ancestor of `ros2_dev`) the refusal reads the file's own header, not its symptoms:

```
MANIFEST ERROR: src/open_mower/launch/tools/EXPECTED_NODES.txt carries the header `NOT A GATE INPUT` — it is the union of the two mutually exclusive variants, a review aid, not a gate input.
```
transcript: raw/05-union-refused-gate-eee9aad-arch-240-2026-12-04.log

exit **2** — a manifest error, not a verdict; the full message names both gate inputs
(`EXPECTED_NODES.simulation.txt    EXPECTED_NODES.hardware.txt`). The union file now declares its
own status (the `# NOT A GATE INPUT` line) and every consumer — `ready_gate.py`, `stub_node.py`,
`stub_graph.launch.py` — refuses it by reading that header, so a renamed copy is still refused.
The launcher refuses it too, before any process starts, and refuses to start anything without an
explicit manifest:

```
[ERROR] [launch]: Caught exception in launch (see debug for traceback): stub_graph.launch.py refuses src/open_mower/launch/tools/EXPECTED_NODES.txt: it carries the header `NOT A GATE INPUT` — the union of the two mutually exclusive variants, a review aid.
```
transcript: raw/06-launcher-refusals-eee9aad-arch-240-2026-12-04.log

```
[ERROR] [launch]: Caught exception in launch (see debug for traceback): stub_graph.launch.py needs manifest:=<pinned variant list> — there is no default on purpose, because the gate's green only means something when the stub graph and ready_gate.py read the SAME list. Gate inputs, generated by `expected_nodes.py --evaluate`: EXPECTED_NODES.simulation.txt  EXPECTED_NODES.hardware.txt.
```
transcript: raw/06-launcher-refusals-eee9aad-arch-240-2026-12-04.log

exit **1** each.

**Pre-change behaviour, at `ros2_dev @ d7ca4b7`** — this page's own branch tip; re-measured by
me on 2026-12-04 at `5b649fe`, its direct parent, whose `launch/tools/` and `launch/ros2/` are
byte-identical at `d7ca4b7` (`git diff --name-only 5b649fe d7ca4b7 -- src/open_mower/launch/tools
src/open_mower/launch/ros2` prints nothing): the union file there carries no header and the gate
catches it by its duplicate names —

```
MANIFEST ERROR: these node names appear in more than one row: joy_teleop, mower_comms
```
transcript: raw/02-union-refused-5b649fe-arch-240-2026-12-04.log

exit **2**. The launcher's `manifest` argument is declared and ignored there: started with no
manifest it builds the union graph — rclpy logs `Publisher already registered for node name:
'mower_comms'`, which only a union-built graph produces — and pairing that graph with the
simulation manifest reports a truthful FAIL:

```
VERDICT: FAIL — 14 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)
```
transcript: raw/04-old-pairing-fail-5b649fe-arch-240-2026-12-04.log

exit **1**, `MISSING  joy`: the union at that tip omits `joy`, which the simulation variant
starts. This page used to quote that FAIL with **7** publisher expectations — the simulation list
gained a publisher row at `542ad10` (branch `ros2_dev`), an ancestor of both tips, so the pairing
prints **8** at either tip. The stub start that runs green at this tip starts `stub_node.py`
directly from the variant manifest
(`--from-manifest src/open_mower/launch/tools/EXPECTED_NODES.simulation.txt`), and the gate then
prints (transcript: raw/03-sim-green-stubnode-5b649fe-arch-240-2026-12-04.log) `VERDICT: PASS — 15 of 15 nodes present, 8 publisher expectations met (AGAINST STUBS — test instruments, not product nodes)`, exit **0**. That FAIL is a stale derived
artifact, not a product failure: on the gate branch the pairing itself is gone — the launcher
takes an explicit `manifest:=` and refuses the union — so regenerate the union list or stop
reading it, but do not "fix" the gate.

The gate needs a graph in the same container (no host networking under the guard), so the stub
process and the gate share one `docker run`. `--stubs` is not decoration — it is what makes the
verdict say it was measured against test instruments.

```bash
cd /ws                                     # the image's shell starts at /
python3 -B src/open_mower/launch/tools/deployed_params_check.py --deployed /data/mower_params
# exit 0. proving lines, copied from the transcript (task-244, at 7dc93a3):
#   comms_params.yaml        recorded 82169e8de5a4…  actual 82169e8de5a4…  MATCH
#   localization.yaml        recorded 625ca87e2228…  actual 625ca87e2228…  MATCH
# DEPLOYED PARAMS CHECK: examined 2 wraps in /ws/src/open_mower/params/deployed against /data/mower_params (6 file(s) there); match 2, sha-disagree 0, source-absent 0, headerless 0.
# VERDICT: PASS — 2 wraps examined, every recorded Source sha256 equals the deployed file's current sha256.
# transcript: raw/07-branch-check-9steps-7dc93a3-dev-244-2026-12-04.log (step 9)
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
- **The gate's green is a green against stubs.** It proves the gate works and the expected-node list is
  real. It proves nothing about the product graph, which does not come up yet.
- **`stub_graph.launch.py` has no default manifest** — at `task/209-union-list-not-gate-input @
  eee9aad` it requires `manifest:=<variant list>` and refuses the union file, so the stubs and
  `ready_gate.py` always read the same list. At `ros2_dev @ d7ca4b7` the argument is still declared
  and ignored — the launcher builds the union graph whatever you pass (measured at `5b649fe`,
  byte-identical instruments, above). The
  per-variant lists are the product gate inputs and cannot be satisfied until the product nodes
  exist.
- **`dep_crosscheck.py` cross-checks three statements of the package graph** — the launch tree, the
  manifests' `exec_depend`s, and the pinned node lists. It says nothing about the container image, the
  recipe, or whether a node actually runs.
- **`env_parity.py` compares name sets and kinds between the two launch trees.** It does not check that
  any name has a *value*, and it does not run anything.
- **`expected_nodes.py` derives its list by executing the launch definition**, not by observing a live
  graph; the `publishes=` column is read from source, not observed.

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

