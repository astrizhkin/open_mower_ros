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
| `recipe_source_delete_check.py` | do the **production** recipes delete a source path a package of this repository needs at configure time? |
| `serial_blob_check.py` | are the six vendored-`serial` library files still byte- and mode-identical to the pinned upstream blob set? |
| `wire_census.py` (+ `wire_census/EXPECTED_WIRES.<profile>.txt`) | do the topic/service/action **names** the tree declares match the names on a live graph capture, per state? (the capture is an input — see [AGENTS.md](AGENTS.md)) |

They are deliberately **not** the launch-side instruments: `dep_crosscheck.py` and the pinned node
lists it reads sat in `src/open_mower/launch/tools/` — because it reads the launch tree, and ownership
follows the directory the file lives in — until the owner ruling of 2026-12-16 (board task-144) moved
them out of the repository to `team/epic/epic-1-ros2/tools/`. A copy of them back under
`src/open_mower/launch/tools/` is the defect that ruling removed, not a second home. The
**config-surface** instruments moved the same way on 2026-12-21 (owner ruling, board task-150: "ok,
relocate tools/config_census to team/epic/epic-1-ros2/tools/config_census") — `census.py`,
`plain_reads.py`, the `fixture.py` pin and the generated `census.json` now sit in
`team/epic/epic-1-ros2/tools/config_census/`, run every round against the worktree by the round driver
instead of as runner steps; a copy of them back under `tools/config_census/` is the same defect, not a
second home, and the repo era is revivable with `git show 5b2a3c9:tools/config_census/<file>`. Instruments that read the **live ROS graph** or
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
runs five of the instruments on this page — `check_manifests.py` (step 1), `package_state.py check`
(step 2 before the build and step 8 after it), `serial_blob_check.py` (step 3),
`image_recipe_check.py` (step 4) and `recipe_source_delete_check.py` (step 5); the gitlink
precondition (step 6) and the build (step 7) are the runner's own work, not instruments of this page.
The runner prints its own step count; this page's numbers are the positions at the time of writing and
the runner is the authority. As of 2026-12-09 exactly one instrument on this page is
**not** runner-invoked: `wire_census.py` — and it is honest about why: its LIVE side is a capture of
a running graph, which the build-only runner cannot produce, so whether and where it joins the chain
(as a capture step + a check step) is a decision for the next graph-level brief, not an accident.
Anything else the team runs — the census drift diff, the MQTT contract check, the graph gates —
was moved out of the repository by task-256 precisely because no runner step invokes it; its
command lines live with it in `team/tools/README.md`, outside the product tree.

## The relocated dev-harness scripts — in `tools/`, but **not** instruments

Per the owner ruling of 2026-12-15 (board task-142), five scripts moved here from `docker/dev/`:
`smoke.sh`, `sim-up.sh`, `sim-down.sh`, `motion_check.py`, `run.sh`. They are **not** check
instruments, the branch-verification runner never invokes them, and they are deliberately kept out
of the table above. Stated honestly:

| script | what it is | honest status on this branch |
|---|---|---|
| `sim-up.sh` · `sim-down.sh` | bring up / tear down the era sim stack — `omqa-*` broker + sim container + network, roslaunch as PID 1, on the `striga-omdebug` (ROS 1 noetic) image | **not runnable on this branch's ROS 2 images** — drives a ROS 1 graph (rosmaster discovery) and sources `/opt/ros/noetic/setup.bash` plus a catkin `devel/setup.bash` this tree does not produce |
| `smoke.sh` | the era two-minute baseline against that stack (botctrl command, motion probe) | same lineage, same not-runnable status; its cross-calls (`sim-up.sh`, `sim-down.sh`, `motion_check.py`) resolve from `tools/` |
| `motion_check.py` | counts/judges ROS 1 topic traffic (`/cmd_vel`, `/joy_vel`) | judged message types come from the ROS 1 image; **needs rospy** — no ROS 2 equivalent lives in these files |
| `run.sh` | starts a dev-image container **printing** the ROS 2 discovery settings (domain 42, range LOCALHOST) | the one ROS 2-facing script of the five, and **not runnable as it stands**: its four known-broken lines (shared-name `docker rm -f omdev2`; `--platform linux/arm64` on an amd64 host; the shared checkout bind read-write into a root container; the final `docker exec`) are task-205's to fix. The settings' rationale is owned by [docker/dev/AGENTS.md](../docker/dev/AGENTS.md) |

They are kept as **reference / revival base**: the runbook, the observation records and the
rationale stay with the dev recipe in
[docker/dev/AGENTS.md](../docker/dev/AGENTS.md) (the ROS 1 sim harness section and the dev-container
section), and the scripts call the config that stayed there (`mosquitto.dev.conf`). The ROS 2
equivalents of what these scripts do are the **per-round acceptance harnesses** — this repository's
runner plus the harness area at `team/tools/` (`TEAM.md` §5 rule 19) — not these files.
