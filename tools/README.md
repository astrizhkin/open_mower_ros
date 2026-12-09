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
| `serial_blob_check.py` | are the six vendored-`serial` library files still byte- and mode-identical to the pinned upstream blob set? |
| `config_census/` | is the recorded dynamic-reconfigure / plain-parameter surface still true, file by file? |

They are deliberately **not** the launch-side instruments: `dep_crosscheck.py` and
`deployed_params_check.py` live in
[`src/open_mower/launch/tools/`](../src/open_mower/launch/tools/) because they read the launch tree,
and ownership follows the directory the file lives in. Instruments that read the **live ROS graph** or
the agent pages are not in this repository at all (`TEAM.md` §5 rule 19, task-256): `expected_nodes.py`,
`env_parity.py`, `ready_gate.py`, `config_census/check_drift.py` and the MQTT fixture live in the
harness area at `team/tools/`, and are passed between roles as artifacts rather than shipped as files
nobody runs.

Every one of them prints **how much it examined**, not only what it found, and they share one exit
convention: **0 green · 1 the answer is no · 2 could not ask**. A check that examined nothing is not a
pass; it exits 2.

How to run them, with the exit code and the output line that proves each one worked, is in
[AGENTS.md](AGENTS.md).

**Which of them run automatically is a specific answer, not "all of them".** `docker/branch-check.sh`
runs seven instruments from this page: `check_manifests.py` (step 1), `config_census/census.py
--expect` (3), `config_census/plain_reads.py --expect` (4), `serial_blob_check.py` (5),
`image_recipe_check.py` (6) and `recipe_source_delete_check.py` (7) before the build, and
`package_state.py check` (10) after it. **Every instrument this page lists is one the runner
invokes.** Anything else the team runs — the census drift diff, the MQTT contract check, the
graph gates — was moved out of the repository by task-256 precisely because no runner step invokes it;
its command lines live with it in `team/tools/README.md`, outside the product tree.
