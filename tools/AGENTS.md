# tools/ — agent guide

The standing check instruments that are not ROS nodes: stdlib-only Python that reads the tree and says
whether it agrees with itself. What the directory is, for a human: [README.md](README.md).

**Evidence for the runs behind this page lives under the epic, not here:
`team/epic/epic-1-ros2/artifacts/`.** This page is instruction, not a change log.

Run them from the **repository root inside the container — which is `/ws`, and is not where the
image's shell starts**: the shell begins at `/`, so every block below opens with `cd /ws`. Run from
`/` and `python3` cannot open the file and exits **2** (`can't open file '//tools/check_manifests.py'`)
— the same code the instruments use for *"could not ask"*, so a wrong directory looks like a broken
tool. These instruments walk **the directory that contains the script**, not your working directory
(`check_manifests.py` resolves its tree from `__file__`), so they never answer about the wrong tree
silently. The container form is owned by [docker/AGENTS.md](../AGENTS.md) and is not repeated here.

**The exit convention, shared by everything on this page: 0 green · 1 the answer is no · 2 could not
ask.** A check that examined nothing exits 2, never 0. Every instrument prints how much it examined
before it prints a verdict; read that number, because a check that examined zero things is an unrun
test wearing a green coat.

**A gitlink is a submodule commit pointer — and since 2026-12-23 (board task-153) the tree-walking
instruments descend into it.** A path whose entry in the git index is mode `160000` is resolved by
that rule — **whether or not this worktree fetched it**; the rule, its reason and the dated flip are
in `gitlinks()` in
[`gitlinks.py`](gitlinks.py), which the tree-walking instruments import, and
[`../docker/AGENTS.md`](../docker/AGENTS.md) states the same rule for the runner's gitlink block (step 6).
What an instrument does with the listed paths follows its subject: `package_state.py` and
`check_manifests.py` list what the pin declares — an ament root manifest at a gitlink root is a
package of this build — while `recipe_source_delete_check.py` keeps skipping and says why in the
line it prints (its subject is a recipe's MAIN build, which never sees a pin that recipe builds in its
own stage and deletes before that build runs). Each prints which role it took:
`gitlinks descended into (…; source: <source>): <n> <paths>`, or `gitlinks skipped (…; source:
<source>): <n> <paths>`. The index is the
authority, and where a bind-mounted linked worktree has no readable index the fallback is the committed
`.gitmodules` path list — never a test of whether files happen to exist. If either line reports 0 in a
tree that has submodules, the rule did not run.

## The instruments this page owns

```bash
cd /ws                                     # the image's shell starts at /
python3 -B tools/check_manifests.py
# exit 0. proving lines — the counts are the instrument's, printed in the tree you are standing in:
# manifests examined: <n>, invalid: 0
# gitlinks descended into (their manifests are packages of this build once the pin carries one; source: <source>): <n> <paths>
# exit 2 when the examined count is zero — in a tree that holds no package.xml it prints:
# CHECK ERROR: no package.xml found under /ws — refusing to report a result

python3 -B tools/package_state.py check
# exit 0. proving line (the count is the tool's, not this page's):
# CHECK PASS: package-state list matches the tree (<n> packages)
# exit 1 on drift, and hard-fails on an EXCLUSION CONFLICT: a package the state list calls built
# while a COLCON_IGNORE marker excludes it.

# The config census pair is NOT on this page any more, and is not runnable from here. The owner
# ruling of 2026-12-21 (board task-150: "ok, relocate tools/config_census to
# team/epic/epic-1-ros2/tools/config_census") moved `census.py`, `plain_reads.py`, the `fixture.py`
# pin and the generated `census.json` out of this repository — they were runner steps 3 and 4 until
# then, and are a team-side round gate run every round against the worktree now (TEAM.md §3). Ownership
# follows the directory the file lives in, so the command lines, the proving lines and the exit-code
# reading for them live with them: `team/epic/epic-1-ros2/tools/config_census/README.md` and
# `team/epic/epic-1-ros2/tools/README.md`. Shape, as measured in `team/epic/epic-1-ros2/acceptance/
# T150/`: the tree is a REQUIRED argument, `python3 -B team/epic/epic-1-ros2/tools/config_census/
# census.py <worktree> --expect`, exit split unchanged (0 clean · 1 the answer is no · 2 could not
# ask, and 2 now also covers a missing or non-tree argument). A `tools/config_census/` reappearing in
# this tree is the defect that ruling removed, not a second home.

python3 -B tools/serial_blob_check.py
# exit 0. proving lines — the banner names the tree it measured (`/ws` in the container):
# == serial vendored blob set: examined 6 of 6 paths under <root> (blob ids + git modes pinned to upstream wjwwood/serial @ 69e0372cf0d3…)
# SERIAL BLOB SET CHECK PASSED: 6 paths examined, every blob id and git mode matches the pinned upstream set.
# exit 1 = the answer is no; each failure names the FILE and which half of the pin moved:
# FAIL BLOB src/lib/serial/src/serial.cc: expected <pinned>, the tree's bytes hash to <actual> — the vendored bytes are not upstream's
# FAIL MODE src/lib/serial/src/impl/unix.cc: expected git mode 100755, the file's owner-execute bit says 100644 — upstream ships these files executable; a chmod changes the vendored set
# exit 2 = CANNOT ASK, and the line says which shape: a pinned path missing or unreadable; a pinned
# path that is **not a regular file** (the line names what it is — a symlink is git mode `120000` with
# a blob of the link target, so the bytes behind a link are not the tree's entry, and they are never
# read through the link); or a `--tree` root that is empty or not a directory, refused with the usage
# line — `--tree "$WT"` with `WT` unset must never become a green about the cwd.
# **The pin is the six-path set, not the directory.** `src/lib/serial` holds ten committed paths and
# upstream @69e0372 has thirty-four; the four not pinned here are ours, not upstream blobs. So an
# addition under `src/lib/serial` is **not flagged** — a seventh library file is examined only once a
# human adds its (path, blob, mode) triple, and this instrument cannot notice that one appeared.
# The pins are (path, blob, git mode) triples in the file; the mode half is what an ids-only check
# misses (both .cc files are 100755 upstream). It measures the WORKING TREE — sha1 of the bytes on
# disk plus the owner-execute bit, `lstat`ed so a symlink is measured as itself — because a
# bind-mounted linked worktree gives no readable git index to the container, and the bytes on disk are
# what the build compiles. `--tree <checkout>` answers the same question about another tree, and the
# banner prints which one.
# Verified 2026-12-09 at the current integration tip: pass 6 of 6; on a throwaway copy with one edited
# byte in serial.cc: FAIL BLOB naming the file (exit 1); on a throwaway copy with `chmod 644` on
# unix.cc: FAIL MODE naming the mode (exit 1); in a checkout without src/lib/serial: exit 2; a pinned
# path replaced by a symlink to identical bytes, by a directory, or by a fifo: exit 2 naming the shape;
# `--tree ""` and `--tree <a regular file>`: exit 2 with the usage line, never a green about the cwd.
# Transcripts: `team/epic/epic-1-ros2/acceptance/T66/raw/` and
# `team/epic/epic-1-ros2/acceptance/T75/raw/`.

python3 -B tools/image_recipe_check.py --dockerfile docker/dev/Dockerfile --image <ref-or-id>
# exit 0. proving line (run inside the dev image, self mode, arch x86_64):
#    ASSERTED  every declared package is installed in the image: <n> of <n> found, 0 missing
# exit 2 = CANNOT ASK: the recipe parsed to zero packages, or no image was named on a docker host.

python3 -B tools/recipe_source_delete_check.py
# exit 0. proving lines (the counts are the instrument's, printed in the tree you are standing in):
# == kept packages examined: <n>
# == configure-time requirements found: <n>
#    (dated example line, era up to 2026-12-23:
#     src/lib/Slic3r <- slic3r_wrapper (src/lib/slic3r_wrapper/CMakeLists.txt:<line>, a relative hop into it)
#     — the resolver was the deleted workspace wrapper; since task-153 this tree prints
#     `== configure-time requirements found: 0`, because no kept package of the main build hops into
#     a gitlink: the pin's own build file hops inside itself, and its package is built in-stage)
# == examined: <n> recipe(s), <n> gitlink path(s), <n> configure-time requirement(s)
#   (the default set is the production family — read the instrument's count, don't carry it:
#    it became three on 2026-12-15 when the desktop twin joined DEFAULT_RECIPES, board task-140)
# RECIPE SOURCE DELETIONS CHECK PASSED: every deleted source path is built and installed in its own stage first, and every package that resolves one is excluded from the main build.
# exit 1 = the answer is no, and every failure line names the recipe FILE, the LINE and the PATH:
# FAIL R1 docker/Dockerfile.proxy:108 — deletes the source path 'src/lib/Slic3r' (/opt/open_mower_ros/src/lib/Slic3r) while no stage copies it and builds it into an install prefix the main build copies in; the packages that need it at configure time are slic3r_wrapper
# FAIL R2 docker/Dockerfile.proxy:108 — deletes the source path 'src/lib/Slic3r' (...) while the main build still builds package 'slic3r_wrapper', which resolves that path in src/lib/slic3r_wrapper/CMakeLists.txt:43 (a relative hop into it); exclude it from the main build (--packages-ignore slic3r_wrapper) or stop deleting the path
# FAIL R3 docker/Dockerfile:87 — the main build sees the submodule 'src/lib/Slic3r' populated and unignored; its own manifest declares the catkin build system (src/lib/Slic3r/package.xml), which this recipe does not build at all, so colcon configures it and the build dies at find_package(catkin); it declares the package name 'slic3r_wrapper' (src/lib/Slic3r/package.xml), which this repository also declares at 'slic3r_wrapper', so colcon dies with 'Duplicate package names not supported' before building anything — delete the tree after the stage that needs it is built, or create src/lib/Slic3r/COLCON_IGNORE at build time
# exit 2 = CANNOT ASK: a named recipe is unreadable, or the tree declares no gitlink so the question has no subject.
# (the R1/R2/R3 example lines above are era output, measured 2026-12-05 against the wrapper-era
#  recipes. Since 2026-12-23 (board task-153) no pair these lines name exists in this tree — the
#  wrapper is deleted, the pin's own manifest is ament, and its package is built in its own stage and
#  removed before the main build — but every arm stays live as a guard for future pins.)
# R3 has TWO failure modes, and knowing only one of them is a gap: a fetched submodule whose own
# manifest is catkin stops the build at `find_package(catkin)` even when no package of this
# repository shares its name, and the duplicate-name case stops it before anything is configured.
# Both were live on this branch at measurement, on different submodules; neither pair survives in
# this tree since 2026-12-23 (the RTK submodule is gone; the Slic3r pin is built from its own ament
# manifest), which is exactly what the arms are kept to catch next time.
# A build-time marker counts wherever the main build inherits it: created in the main stage, or in the
# stage the main stage copies its whole workspace from. Marking in the fetch stage is what makes the
# fetched tree buildable for every later stage, so a check that looked only at the main stage would
# report a false red against a recipe that fixed the defect one stage earlier.
# R3 answers only where a submodule was FETCHED: in an unfetched tree the instrument prints
# `NOT EXAMINED` for that path and counts it, because the manifest it carries is unreadable there. A
# green with `not examined:` lines is a green that did not look — fetch every submodule the runner
# names, then re-run.
# Verified 2026-12-05 at the integration tip with both submodules fetched: red on the recipes as
# merged — 5 findings across the two production recipes, including R3 on the catkin submodule an
# earlier version of this check passed over — green with nothing unexamined on the fixed recipes, and
# red on four of five planted inconsistencies. The fifth plant is green because a fetch-stage marker
# makes it a correct recipe; that is recorded with its reason in the transcripts, because a negative
# control that stops being negative when the recipe around it changes is how a gate quietly stops
# guarding.
# Transcripts: `team/epic/epic-1-ros2/artifacts/task-276/raw/`.

python3 -B tools/wire_census.py regen --profile <profile>            # stdout: the pin file
python3 -B tools/wire_census.py check --profile <profile> --state <NAME=value …> \
    --capture <dir-with-topics-services-actions.txt>
# The wire-name census crosses three statements of the graph's NAMES (topics/services/actions):
# DECLARED (grep-derived endpoint literals in the profile packages + the launch files' remap
# pairs), PINNED (`tools/wire_census/EXPECTED_WIRES.<profile>.txt`, generated by the regen line —
# a hand-edited pin is refused as PINNED-STALE) and LIVE (a capture directory: `ros2 topic list -t`,
# `ros2 service list -t`, `ros2 action list -t` taken at a bring-up). Everything else on this page
# answers from the tree alone; this instrument's third input is a CAPTURE of a running graph,
# which it neither produces nor verifies — it is therefore not a plain runner step and is only
# as fresh as the capture it is pointed at; it refuses an empty capture with exit 2.
# exit 0. proving line (the counts are the instrument's):
# WIRE CENSUS: examined declared=<n> pin=<n> live=<n> ; drift 0 (state: <NAME=value, …>)
# exit 1 = the answer is no; each failure line names its direction — [MISSING] declared-not-live,
# [UNEXPECTED] live-not-declared, [TYPE-MISMATCH] name on both sides different type (never
# allow-listable), [PINNED-STALE] the pin no longer restates the tree (regen is the fix),
# [STALE-ALLOW] an allow entry that explains nothing. Legitimate exceptions are allow entries
# with reason text, per entry or `regex:` — an entry going stale is a failure, the dep_crosscheck
# rule. Names conditional on a state (the hw-comm tap on OM_HWCOMMPUB; the latency pubs on
# `publish_latency`) are pinned per state: the OFF capture FAILS if the tap name is on the wire,
# the ON capture FAILS if it is missing — the state the capture was taken under must be named on
# the command line, and the instrument says which state it answered for.
# Verified 2026-12-09 at ros2_dev @ 4bc5325 against a live capture of the committed
# `_gps.launch.py` graph taken from the production image built at that same base (no build in the
# loop): green drift 0 in both OM_HWCOMMPUB states, and red on planted faults in a throwaway copy
# — renamed publisher literal caught by name on both sides, changed message type caught by type,
# a declared-not-live allow entry explaining exactly one row, and a bogus entry failing STALE-ALLOW.
# Transcripts: `team/epic/epic-1-ros2/acceptance/T65/raw/` (capture scripts beside them in
# `acceptance/T65/scripts/`). Adding a graph = adding a profile (launch files + packages +
# conditional names) to PROFILES in the tool. Graphs that HAVE profiles now: `gps-radio` (T65) and
# `mower-comms` (H5 — its pair transcripts are in `acceptance/H5/raw/`). Which graph is next is
# named by that task's brief, not by this page.
```

**The counts inside these proving lines belong to the instruments, not to this page.** The census
figures move when a `.cfg` gains or loses its codegen block, and the package counts move when a port
lands. Quote them from your own run; do not carry them between trees.

Two things about the census pair, because they are the reason both exist: they assert the **same**
fixture invariant — per-file parameter **name sets** plus a per-file **migration state** — and a
malformed fixture is refused with **exit 2** by both, so a broken instrument cannot certify the tree.
**Totals are reported, never asserted**: a total that can only shrink as ports land is a countdown, not
a regression test. Quoting the pinned total as "the configuration surface" is wrong — the live surface
is a different number and both are printed.

## What this page does not cover

- **The five relocated dev-harness scripts that now sit in `tools/` (`smoke.sh`, `sim-up.sh`,
  `sim-down.sh`, `motion_check.py`, `run.sh`) are not check instruments and are not owned by this
  page.** Nothing in the branch-verification runner invokes them; their honest status is in
  [README.md](README.md) and their runbook stays with the dev recipe in
  [../docker/dev/AGENTS.md](../docker/dev/AGENTS.md).
- **The launch-side instruments are not here and not runnable from here.** `dep_crosscheck.py`,
  `gate_manifest.py` and the pinned node lists left this repository on 2026-12-16 (owner ruling,
  board task-144) and live at `team/epic/epic-1-ros2/tools/` — backticked deliberately: `team/` is
  outside the worktree, so that is a team reference, not a link. Until then they sat under
  `src/open_mower/launch/tools/` and the cross-check was runner step 11; the census pair joined that
  sentence on 2026-12-21 (owner ruling, board task-150) from `tools/config_census/`, where it had been
  runner steps 3 and 4 — the gate did not go away, the step did; the command lines and their
  exit-code reading are still owned by
  [../src/open_mower/launch/AGENTS.md](../src/open_mower/launch/AGENTS.md). Ownership follows the
  directory the file lives in; a page claiming all of them is how the same commands get several
  owners and start drifting. The instruments that read the **live graph** (`ready_gate.py`,
  `expected_nodes.py`, `env_parity.py`) are not in this repository; they live in the harness area at
  `team/tools/launch/`, and their command lines are in `team/tools/README.md`, not on any page here.
- **`image_recipe_check.py` compares exactly one recipe, in one direction.** It reads the
  `--dockerfile` you hand it, and the branch-verification runner hands it
  `docker/dev/Dockerfile`. It asserts only *declared ⊆ installed* — and reports the reverse with
  counts, because the base image alone carries hundreds of undeclared packages. **The production
  recipes are not its subject and never can be:** `docker/Dockerfile` and `docker/Dockerfile.proxy`
  declare no apt names at all, and the desktop twin `docker/Dockerfile.omdebug` adds nothing beyond
  its two documented PlotJuggler GUI names — every workspace dependency of the family is computed at
  build time by rosdep — so a
  declared-versus-installed comparison of them is vacuous. What checks them is
  `recipe_source_delete_check.py` above (runner step 5), which asks the different question a recipe
  like that can actually answer: does it delete, or hand to colcon unignored, a source path the tree
  needs at configure time.
- **`check_manifests.py` proves manifests parse, not that they are correct**, and
  `package_state.py check` proves the state list matches the tree, not that the classification is
  right.
- **The MQTT contract check is not here and not in this repository.** `team/tools/mqtt_fixture/` is
  harness-side: nothing in the branch-verification runner runs it, so a green branch check says
  nothing about the outbound MQTT/BSON contract. Its command lines live with it in
  `team/tools/README.md`.
- **The runner's ordering is not here.** Which of these run automatically, and in what order, is the
  root page's: [../AGENTS.md](../AGENTS.md).
