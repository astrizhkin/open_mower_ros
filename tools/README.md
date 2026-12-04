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
| `quote_gate.py` | do the agent pages quote only lines that appear in the transcripts **they themselves name** — and which transcripts does no page cite? |

They are deliberately **not** the launch-side instruments: `dep_crosscheck.py`, `expected_nodes.py`,
`env_parity.py` and `ready_gate.py` live in
[`src/open_mower/launch/tools/`](../src/open_mower/launch/tools/) because they read the launch tree and
the live ROS graph, and ownership follows the directory the file lives in.

Every one of them prints **how much it examined**, not only what it found, and they share one exit
convention: **0 green · 1 the answer is no · 2 could not ask**. A check that examined nothing is not a
pass; it exits 2.

How to run them, with the exit code and the output line that proves each one worked, is in
[AGENTS.md](AGENTS.md).

**Which of them run automatically is a specific answer, not "all of them".** `docker/branch-check.sh`
runs five of the instruments on this page — `check_manifests.py`, `config_census/census.py --expect`,
`config_census/plain_reads.py --expect`, `image_recipe_check.py`, `package_state.py check` — at steps
1, 3, 4, 5 and 7, between the ignore generator and the build. **`mqtt_fixture/` is run by nothing in
this tree**: no script, no workflow, no runner step invokes it, so a green branch check says nothing
at all about the MQTT contract. Treat that directory as a tool you run yourself, or not at all.

**`quote_gate.py` is run by nothing either, deliberately** — and unlike `mqtt_fixture/` that is not an
oversight to fix: it reads the agent pages **and** the epic's transcripts, which live in `team/`,
outside the repository, while the runner mounts only the tree. It is the one instrument here that does
not read the tree at all: it checks that the pages' quotes trace to the transcripts the pages name, in
both directions. The invocation, the failure shapes and the limit (string agreement, not causation) are
in [AGENTS.md](AGENTS.md).
