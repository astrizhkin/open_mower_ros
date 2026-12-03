# tools/

The standing check instruments that are **not ROS nodes**: small stdlib-only Python programs that read
the tree and say whether it agrees with itself. They are what the team leans on, because this repository
has almost no unit tests — so an unrun or vacuous check here is more dangerous than a missing test.

What is here, in one line each:

| instrument | the question it answers |
|---|---|
| `check_manifests.py` | does every `package.xml` in the tree parse? |
| `package_state.py` (+ `PACKAGE_STATE.txt`) | does the committed per-package state list match the tree, and is any package both "built" and excluded? |
| `image_recipe_check.py` | does the dev image recipe declare packages that the image it runs in actually has? |
| `config_census/` | is the recorded dynamic-reconfigure / plain-parameter surface still true, file by file? |
| `mqtt_fixture/` | is the outbound MQTT/BSON topic contract still the shape the app consumes? |

They are deliberately **not** the launch-side instruments: `dep_crosscheck.py`, `expected_nodes.py`,
`env_parity.py` and `ready_gate.py` live in
[`src/open_mower/launch/tools/`](../src/open_mower/launch/tools/) because they read the launch tree and
the live ROS graph, and ownership follows the directory the file lives in.

Every one of them prints **how much it examined**, not only what it found, and they share one exit
convention: **0 green · 1 the answer is no · 2 could not ask**. A check that examined nothing is not a
pass; it exits 2.

How to run them, with the exit code and the output line that proves each one worked, is in
[AGENTS.md](AGENTS.md). They are run automatically, in order, by `docker/branch-check.sh`.
