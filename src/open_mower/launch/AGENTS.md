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
source install/setup.bash
OM_HW_SIMULATION=True ros2 launch open_mower open_mower.launch.py
# exit 1. the marker — the package the launch dies naming — copied from the transcript:
# @@P13@@

ros2 launch open_mower open_mower.launch.py        # hardware variant: OM_HW_SIMULATION unset, as striga.env ships it
# exit 1. marker:
# @@P14@@
```

**`ros2 launch`'s exit code is never the verdict.** The start is red at the SHA on the last line of this
file, and the marker is a property of **that commit**, not of the epic: on a different branch the same
command names a different package. Record the commit with the marker every time you quote it.

The variant switches this tree reads: `OM_HW_SIMULATION` (simulation vs hardware), `OM_TELEOP_ENABLED`,
and `OM_DRIVE_ESC_TYPE` ∈ {`hoverboard4x4`, `odrive_can4x4`} — the last one selects an include file by
name, so a typo is a hard error, not a default. `launch/README.md` owns the full env matrix; it is not
repeated here, and a second copy of that table in this repository is a known twice-seen failure mode.

## The launch-side gates

These four live in `launch/tools/`, so they are owned **here**, not by
[../../../tools/AGENTS.md](../../../tools/AGENTS.md). Run them from the repository root.

```bash
python3 -B src/open_mower/launch/tools/dep_crosscheck.py
# exit 0. proving line:
# @@P15@@
# A stale allow-list entry is a failure, not a comment: an entry that explains nothing is a
# statement about the tree that has stopped being true.

python3 -B src/open_mower/launch/tools/expected_nodes.py --evaluate \
    src/open_mower/launch/ros2 open_mower.launch.py --variant simulation
# exit 0. proving line:
# @@P16@@
# --variant hardware is the other gate input. Both lists are DERIVED artifacts: a hand-edited
# list stops being a check. Any change under launch/ros2/** is not done until this has run and
# the lists have been regenerated.

python3 -B src/open_mower/launch/tools/env_parity.py check \
    src/open_mower/launch src/open_mower/launch/ros2
# exit 0. proving line:
# @@P17@@

python3 -B src/open_mower/launch/tools/ready_gate.py \
    --manifest src/open_mower/launch/tools/EXPECTED_NODES.txt --stubs
# exit 0. proving line — the "AGAINST STUBS" clause is part of the line, not a footnote:
# @@P18@@
```

The gate run needs a graph in the same container (no host networking under the guard), so it is paired
with the stub graph: `ros2 launch src/open_mower/launch/tools/stub_graph.launch.py`. `--stubs` is not
decoration — it is what makes the verdict say it was measured against test instruments.

## What this page does not cover

- **The start is red, and nothing here makes it green.** A red gate on a known-red tree is honest; a
  page that quietly omits the red is how the next agent mistakes someone else's known failure for their
  own.
- **The gate's green is a green against stubs.** It proves the gate works and the expected-node list is
  real. It proves nothing about the product graph, which does not come up yet.
- **`stub_graph.launch.py` always builds its nodes from `EXPECTED_NODES.txt`** — the union list. The
  per-variant lists are the product gate inputs and cannot be satisfied until the product nodes exist;
  pairing a variant manifest with the stub graph tests a graph the stubs do not start.
- **`dep_crosscheck.py` cross-checks three statements of the package graph** — the launch tree, the
  manifests' `exec_depend`s, and the pinned node lists. It says nothing about the container image, the
  recipe, or whether a node actually runs.
- **`env_parity.py` compares name sets and kinds between the two launch trees.** It does not check that
  any name has a *value*, and it does not run anything.
- **`expected_nodes.py` derives its list by executing the launch definition**, not by observing a live
  graph; the `publishes=` column is read from source, not observed.

Verified at e4ece2516ffbb5a8a7c999f1700256947f0d9b0a on 2026-12-03 · linux/amd64 · image
`sha256:14ec69b28c4ef3efb9af320af97da0d1dffc7ae7d2c9f19f4971d064dd5c88bc` · evidence:
`team/epic/epic-1-ros2/artifacts/task-204/e4ece25-developer-agents-verify-2026-12-03.md`
