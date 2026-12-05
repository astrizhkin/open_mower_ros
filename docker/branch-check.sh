#!/usr/bin/env bash
# The one branch-verification entry point. TEAM.md §2.2 points the standing build loop here.
#
# WHY THIS FILE EXISTS (task-166, from QA's task-163 §2)
# Before this change **nothing in the tree ran the config-census tools**. Not the standing
# loop written in TEAM.md §2.2, not any Dockerfile, not the one workflow, not smoke.sh, not
# pre-commit. `census.py --expect` and `plain_reads.py --expect` were hand-run instruments,
# and the only pointer the product tree gave a human (`plain_reads.py --expect`, in both
# navigation-layer READMEs) was the one that stayed green when a port deleted a
# `generate_dynamic_reconfigure_options()` block without flipping the fixture state.
# So this is not a refactor of an existing gate: **it is the first runner.** An instrument
# nobody invokes is not a gate (TEAM.md §3).
#
# WHAT IT RUNS, IN THIS ORDER — 11 steps
#   1 tools/check_manifests.py                      pre-build: every package.xml must parse
#   2 docker/gen-colcon-ignore.sh                   the marker set, derived from the tree
#   3 tools/config_census/census.py --expect        the config surface: state + name sets
#   4 tools/config_census/plain_reads.py --expect   the same fixture assertion + the plain reads
#   5 tools/image_recipe_check.py                   pre-build: the DEV recipe vs the image it runs in
#   6 tools/recipe_source_delete_check.py           pre-build: the PRODUCTION recipes vs the tree's
#                                                 configure-time source paths (a gitlink a recipe
#                                                 deletes, or hands to colcon unignored)
#   7 submodule_precondition                        the vendored Slic3r fork: populated, and
#                                                 ignored by colcon. Pre-build, and it MUTATES
#                                                 the tree: it creates src/lib/Slic3r/COLCON_IGNORE
#   8 colcon build --merge-install                  the build itself
#   9 tools/package_state.py check                  post-build: state list vs tree
#  10 src/open_mower/launch/tools/dep_crosscheck.py launch tree vs manifest vs pinned lists
#  11 src/open_mower/launch/tools/deployed_params_check.py
#                                                 params/deployed/ wraps vs the deployed files
#
# Step 6 is task-276's, and it exists because step 5 only ever read ONE recipe. At `ros2_dev`
# both production recipes were broken and nothing could see it: `docker/Dockerfile.proxy` ran
# `rm -rf /opt/open_mower_ros/src/lib/Slic3r` with the stage that builds that tree commented out,
# and `docker/Dockerfile` never deleted nor ignored the fetched submodule, so its main build died
# on `Duplicate package names not supported`. One defect, two symptoms. The step is static — it
# reads the recipes and the tree, costs milliseconds — and it sits with the other pre-build
# environment checks, before the build is paid for. Its failure lines name the recipe FILE and LINE
# and the SOURCE PATH, because a gate that says "inconsistent" without naming both is not actionable.
#
# Step 7 exists because the build used to answer differently depending on whether someone had
# happened to fetch a submodule, and neither answer named itself. `src/lib/Slic3r` is a gitlink
# (mode 160000 in `git ls-files -s`, listed in `.gitmodules`), so it is EMPTY in a fresh worktree:
#   empty      -> `slic3r_wrapper`'s own CMakeLists refuses (the `SLIC3R_VENDORED_DIR` guard)
#                 part-way through the build, and every step after the build is unreachable.
#   populated  -> the fork carries its OWN catkin wrapper, `src/lib/Slic3r/package.xml`, whose
#                 `<name>` is also `slic3r_wrapper`. colcon indexes both manifests and dies with
#                 "Duplicate package names not supported" before a single package is built.
# The marker colcon needs cannot be versioned from this repository — a file inside a submodule
# belongs to the fork — and `docker/gen-colcon-ignore.sh --apply` must not be pointed at it
# either: that writes into a submodule and reports the superproject as modified. So the runner
# creates it here, at build time, and never commits it. The stamp consequence is owned by the root
# AGENTS.md: a populated tree then shows exactly one source-level dirty line, ` M src/lib/Slic3r`,
# and that line is this marker, not someone's edit.
# The step refuses with **2 — could not ask** when the submodule is not populated, printing the
# exact command that fixes it, rather than skipping. A step that quietly passes in the tree where
# its subject is absent is the same defect as a tool that counts a gitlink as a package: the
# answer depends on incidental tree state. It sits immediately BEFORE the build, not at the top of
# the run, so every step that was already reachable in an empty tree stays reachable.
# The check is unconditional on purpose: it is tied to `src/lib/slic3r_wrapper`, the one package
# in this tree that consumes the fork (its CMakeLists names `../Slic3r`). If that package ever
# goes, this step goes in the same commit — a conditional here could skip.
#
# Step 11 is task-244's, and it carries the runner's only HOST dependency: it reads the
# machine's deployed parameter directory, so the invocation must bind-mount it read-only
# (`-v $WS/striga-container/mower_params:/data/mower_params:ro` — the root AGENTS.md runner
# block owns the line). Without the mount the step exits **2 — could not ask — and stops the
# run**: a runner that passed because the owner's directory was not mounted would be a green
# coat, not a gate. The step never writes to the deployed side.
#
# Steps 1, 2 and 9 are the ones TEAM.md §2.2 already named, in the same positions: the
# manifest check and the ignore generator BEFORE the build, the package-state check AFTER
# it. Steps 3, 4 and 9 are the ones nothing used to run.
#
# Step 5 is task-186's, and its position is the point. At `6b31e04` the recipe in the tree
# (`docker/dev/ros2/Dockerfile`) declared **0 nav2 packages** while the image every role was
# building against carried **8** — the image had come from `task/153`, a branch that was never
# merged — and no gate could see it. A build in an environment that does not match the recipe
# spends 2.5 minutes producing a result that does not describe the tree, so the environment is
# checked BEFORE the build, and a red there stops the run before the build is paid for.
#
# EXIT RULE — the part that makes it a gate
# Each step runs **unpiped**, so its output reaches the terminal as it happens and its real
# exit status is the one captured. The code is printed on its own line. The **first
# non-zero step ends the run** and the script exits with **that** code, so a caller can
# still tell 1 (the answer is no) from 2 (could not ask) — the split the sibling gates use.
# `set -e` is deliberately NOT used: it aborts before the code is printed, which is exactly
# the failure mode this script exists to remove (a gate that stops without saying why).
#
# ENVIRONMENT
# Run it inside the ROS 2 dev image, where the image entrypoint has sourced
# /opt/ros/jazzy/setup.bash. Override the entrypoint and step 8 dies with 127 /
# "Could not find ament_cmake" — that is an environment fault, not a code fault, and the
# line below says which. Native amd64 on this host (§4.5); the header prints the arch so
# the evidence names what it measured.
#
# Usage (from the host, under the guard):
#   docker run --rm --platform linux/amd64 -v $WS/wt/<tree>:/ws \
#     -v $WS/striga-container/mower_params:/data/mower_params:ro <image> \
#     bash -lc 'cd /ws && ./docker/branch-check.sh'
# (the mower_params ro-mount is required by step 11; without it step 11 exits 2 — could not
#  ask — which is the honest red, not a skip. The canonical line is owned by root AGENTS.md.)
#
# WHICH IMAGE step 5 compares against — and why no id is written in this file
# TEAM.md §1.3 carries no image id on purpose: ids change on every rebuild and a stale id in
# a contract is worse than no id. So the image is an **argument**:
#   docker run --rm --platform linux/amd64 -v $WS/wt/<tree>:/ws <image> \
#     bash -lc 'cd /ws && ./docker/branch-check.sh --image <the ref you just ran>'
# Inside the container there is no docker, so with `--image` named the step says so and
# inspects **the environment it is running in** — which is the image the build is about to
# use — printing a fingerprint of the installed-package set instead of an id (an image id is
# not readable from inside a container). Run the tool itself on the host with `--image <ref>`
# and it prints the id it inspected; the two measurements carry the same fingerprint.
# **Omitting `--image` is not a skip:** step 5 still runs, still prints both examined counts,
# and can still stop the run.
set -uo pipefail

cd "$(dirname "$0")/.." || { echo "branch-check: cannot reach the repo root"; exit 2; }

IMAGE=""
while [ $# -gt 0 ]; do
  case "$1" in
    --image)
      if [ $# -lt 2 ] || [ -z "$2" ]; then
        echo "branch-check: --image needs a value (a ref or id; no id is hard-coded here)"
        exit 2
      fi
      IMAGE="$2"; shift 2 ;;
    --image=*)
      IMAGE="${1#--image=}"; shift ;;
    -h|--help)
      echo "usage: ./docker/branch-check.sh [--image <ref-or-id>]"
      echo "Run it inside the ROS 2 dev image. --image names the image step 5 compares the"
      echo "recipe against; inside a container the step inspects the container it runs in."
      exit 0 ;;
    *)
      echo "branch-check: unknown argument '$1' (usage: ./docker/branch-check.sh [--image <ref-or-id>])"
      exit 2 ;;
  esac
done

STEPS=0
FAILED=""

run_step () {          # run_step <n> <label> <command...>
  local n="$1" label="$2"; shift 2
  printf '\n=== step %s: %s\n' "$n" "$label"
  "$@"                 # unpiped: stdout/stderr straight through, rc is the command's own
  local rc=$?
  printf -- '--- step %s (%s): EXIT=%d\n' "$n" "$label" "$rc"
  STEPS=$((STEPS+1))
  if [ "$rc" -ne 0 ]; then
    FAILED="step $n ($label) exit $rc"
    printf '\nBRANCH CHECK STOPPED: %s\n' "$FAILED"
    printf 'Steps after it did not run. The exit code above is the step'"'"'s own, not the harness'"'"'s.\n'
    if [ "$label" = "colcon build --merge-install" ] && [ "$rc" -ge 126 ]; then
      printf 'That looks like an ENVIRONMENT fault, not a code fault: colcon is not runnable here.\n'
      printf 'The image entrypoint sources /opt/ros/jazzy/setup.bash; if you overrode the entrypoint,\n'
      printf 'source it yourself (TEAM.md §2.2).\n'
    fi
    exit "$rc"
  fi
}

printf '== branch-check: %s\n' "$(pwd)"
printf '== arch=%s  python=%s  colcon=%s\n' \
  "$(uname -m)" "$(python3 -V 2>&1)" "$(command -v colcon || echo 'NOT ON PATH')"
printf '== step 5 image argument: %s\n' \
  "${IMAGE:-none — step 5 inspects the image this run is executing in}"

# ---------------------------------------------------------------------------------------
# Step 7 — the vendored Slic3r submodule, populated and ignored (see the header)
# ---------------------------------------------------------------------------------------
SLIC3R_SUBMODULE="src/lib/Slic3r"
# The same populated test `src/lib/slic3r_wrapper/CMakeLists.txt` applies to
# `SLIC3R_VENDORED_DIR`, so the runner and the package cannot disagree about what
# "populated" means.
SLIC3R_POPULATED_TEST="$SLIC3R_SUBMODULE/src/CMakeLists.txt"
SLIC3R_FIX_CMD="git submodule update --init src/lib/Slic3r"

submodule_precondition () {
  if [ ! -f "$SLIC3R_POPULATED_TEST" ]; then
    printf 'SUBMODULE NOT POPULATED: %s is a git submodule (.gitmodules) and is empty in this tree.\n' "$SLIC3R_SUBMODULE"
    printf 'slic3r_wrapper cannot configure without it: the build would fail part-way through with a\n'
    printf 'CMake error and leave the post-build steps unreachable. Run this, then re-run the runner:\n'
    printf '  %s\n' "$SLIC3R_FIX_CMD"
    printf 'Exit 2 = could not ask. The tree cannot answer the build question; it is no verdict on the code.\n'
    return 2
  fi
  if [ ! -f "$SLIC3R_SUBMODULE/COLCON_IGNORE" ]; then
    : > "$SLIC3R_SUBMODULE/COLCON_IGNORE" || {
      printf 'CANNOT WRITE THE BUILD MARKER: %s/COLCON_IGNORE could not be created.\n' "$SLIC3R_SUBMODULE"
      printf 'Without it colcon dies with "Duplicate package names not supported: slic3r_wrapper", because\n'
      printf 'the fork'"'"'s own manifest (%s/package.xml) declares that same package name.\n' "$SLIC3R_SUBMODULE"
      return 2
    }
    printf 'created %s/COLCON_IGNORE — the build marker for the fork'"'"'s own catkin manifest.\n' "$SLIC3R_SUBMODULE"
  else
    printf 'build marker already present: %s/COLCON_IGNORE\n' "$SLIC3R_SUBMODULE"
  fi
  printf 'Expected tree state afterwards: the superproject reports one source-level dirty line,\n'
  printf '" M %s". That is this marker — it cannot be committed from this repository, so do not\n' "$SLIC3R_SUBMODULE"
  printf '"clean" it with git checkout; take the clean-tree stamp before this step, or with that line.\n'
  return 0
}

run_step 1 "check_manifests"        python3 -B tools/check_manifests.py
run_step 2 "gen-colcon-ignore"      ./docker/gen-colcon-ignore.sh
run_step 3 "census --expect"        python3 -B tools/config_census/census.py --expect
run_step 4 "plain_reads --expect"   python3 -B tools/config_census/plain_reads.py --expect

RECIPE_ARGS=(--dockerfile docker/dev/ros2/Dockerfile)
if [ -n "$IMAGE" ]; then RECIPE_ARGS+=(--image "$IMAGE"); fi
run_step 5 "image recipe vs image"  python3 -B tools/image_recipe_check.py "${RECIPE_ARGS[@]}"

run_step 6 "production recipes vs configure-time sources" python3 -B tools/recipe_source_delete_check.py
run_step 7 "vendored Slic3r submodule precondition" submodule_precondition

run_step 8 "colcon build --merge-install" colcon build --merge-install
run_step 9 "package_state check"    python3 -B tools/package_state.py check
run_step 10 "dep_crosscheck"        python3 -B src/open_mower/launch/tools/dep_crosscheck.py
run_step 11 "deployed params vs wraps" python3 -B src/open_mower/launch/tools/deployed_params_check.py --deployed /data/mower_params

printf '\nBRANCH CHECK PASSED: %d steps, every one exit 0.\n' "$STEPS"
exit 0
