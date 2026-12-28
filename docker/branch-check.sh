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
# WHAT IT RUNS, IN THIS ORDER — 8 steps
#   1 tools/check_manifests.py                      pre-build: every package.xml must parse
#   2 tools/package_state.py check                  pre-build: the package-state census vs the
#                                                 committed list — tree-derived counts (it ran as
#                                                 docker/gen-colcon-ignore.sh's marker dry run until
#                                                 the owner ruling of 2026-12-15 retired that
#                                                 generator, board task-139; same step as 8, run
#                                                 early so a drift red lands before the build is
#                                                 paid for)
#   3 tools/serial_blob_check.py                    pre-build: the vendored-serial blob set —
#                                                 bytes AND git modes of the six pinned files
#   4 tools/image_recipe_check.py                   pre-build: the DEV recipe vs the image it runs in
#   5 tools/recipe_source_delete_check.py           pre-build: the PRODUCTION recipes vs the tree's
#                                                 configure-time source paths (a gitlink a recipe
#                                                 deletes, or hands to colcon unignored)
#   6 submodule_precondition                        EVERY gitlink this tree declares: populated, and
#                                                 how it relates to the colcon build. Since 2026-12-23
#                                                 (board task-153) an ament-manifest pin - today's
#                                                 Slic3r gitlink - is a package of this build: the step
#                                                 says DECLARED+BUILT and leaves it unmarked. A catkin
#                                                 pin would still need a marker, and the step MUTATES
#                                                 the tree in that case: it creates a build-time
#                                                 COLCON_IGNORE inside each such submodule
#   7 colcon build --merge-install                  the build itself
#   8 tools/package_state.py check                  post-build: state list vs tree
#     (an ELEVENTH step, the dependency cross-check, was moved OUT of the repository by the owner
#     ruling of 2026-12-16, board task-144: 'the tools at src/open_mower/launch/tools might be
#     useful but they should live not in the repository'. It is still a gate that runs every round,
#     just not from inside the tree: team/epic/epic-1-ros2/tools/dep_crosscheck.py <worktree>, with
#     the pinned lists beside it and a SHA256SUMS custody manifest — see
#     team/epic/epic-1-ros2/acceptance/T144/. A checker nobody runs is not a gate; a checker the
#     repository no longer ships cannot be a step either.)
#     (a THIRD and a FOURTH step, the config census pair, left the same way by the owner ruling of
#     2026-12-21, board task-150: 'ok, relocate tools/config_census to
#     team/epic/epic-1-ros2/tools/config_census'. Purpose analysis: the pair's production use is zero,
#     its keeper value is the contract tripwire — a renamed parameter or a deleted codegen block
#     without a pin flip goes red — so relocation over keep/delete. They are still gates and they
#     still run every round, just not from inside the tree:
#     team/epic/epic-1-ros2/tools/config_census/census.py <worktree> --expect and
#     team/epic/epic-1-ros2/tools/config_census/plain_reads.py <worktree> --expect, with the fixture
#     and the generated census.json beside them under the SHA256SUMS custody manifest — see
#     team/epic/epic-1-ros2/acceptance/T150/. **The gate did not go away, the step did.** Exit split
#     unchanged (0 clean · 1 the answer is no · 2 could not ask) — and 2 now also covers the missing
#     tree argument, because a tool that no longer sits inside the tree must be told which tree.)
#
# Step 3 is task-66's, from the H2 review's carry-in C9. The vendored `wjwwood/serial` under
# `src/lib/serial` is carried UNMODIFIED and that is a property: the H0 review proved its six
# library files byte-identical to upstream `69e0372cf0d3…`, and the H2 review re-proved them at
# the tree INCLUDING file modes — both `.cc` files are `100755` upstream, so an ids-only pin
# would stay green through a mode-only change. Both proofs were hand-run `ls-tree`/`hash-object`
# steps inside acceptance records: the property was verified twice and guarded zero times. The
# instrument pins blob id AND git mode per file, and reads the WORKING TREE by hashing bytes and
# stat-ing the mode — `git ls-tree` is not an option in this runner's own environment, because a
# bind-mounted linked worktree has a `.git` pointer to a host path the container cannot read (the
# same fault step 6 names for its inputs). Its fixture lives in the tool, the same
# fixture-not-generator trust chain as the census pair, with provenance in the file's own
# docstring. It sits with the other static tree checks, before the build: a red here is
# milliseconds wide and should stop a run before it pays for a build that describes bytes the
# epic says are not ours to change.
#
# Step 5 is task-276's, and it exists because step 4 only ever read ONE recipe. At `ros2_dev`
# both production recipes were broken and nothing could see it: `docker/Dockerfile.proxy` ran
# `rm -rf /opt/open_mower_ros/src/lib/Slic3r` with the stage that builds that tree commented out,
# and `docker/Dockerfile` never deleted nor ignored the fetched submodule, so its main build died
# on `Duplicate package names not supported`. One defect, two symptoms. The step is static — it
# reads the recipes and the tree, costs milliseconds — and it sits with the other pre-build
# environment checks, before the build is paid for. Its failure lines name the recipe FILE and LINE
# and the SOURCE PATH, because a gate that says "inconsistent" without naming both is not actionable.
#
# Step 6 exists because the build used to answer differently depending on whether someone had
# happened to fetch a submodule, and neither answer named itself. A gitlink (mode 160000 in
# `git ls-files -s`, declared in `.gitmodules`) is EMPTY in a fresh worktree, so for each one:
#   empty      -> the tree cannot answer the build question. For `src/lib/Slic3r` specifically,
#                 `slic3r_wrapper`'s own CMakeLists refuses (the `SLIC3R_VENDORED_DIR` guard)
#                 part-way through the build, and every step after the build is unreachable.
#   populated  -> the submodule's OWN manifest reaches colcon. What kills the build depends on the
#                 manifest, and both deaths were measured on this branch:
#                   src/lib/Slic3r       its `<name>` is also `slic3r_wrapper`, so colcon dies with
#                                        "Duplicate package names not supported" before a single
#                                        package is built. This is the gitlink live in the tree now.
#                   src/lib/ntrip_client its build system was catkin, so colcon configured it and it
#                                        died at `find_package(catkin)`. `colcon list` in the pinned
#                                        dev image indexed it as `ntrip_client (ros.catkin)`. That
#                                        gitlink is gone (task-279): the RTK/NTRIP client is the
#                                        distro deb, pulled by open_mower's own <exec_depend>.
# So the step covers EVERY gitlink the tree declares, not the one that hurt first. A step tied to a
# single path is a step that stays green while the next submodule breaks the build, and the second
# symptom of exactly that was the production build that stopped on `ntrip_client` after the Slic3r
# layer had already gone green.
# The gitlink set comes from the same rule as `tools/gitlinks.py`: the git index is the authority,
# and where it cannot be read — a linked worktree bind-mounted into
# a container has a `.git` POINTER FILE to a host path that does not exist inside the container, so
# `git ls-files` dies with `fatal: not a git repository` — the fallback is the committed `.gitmodules`
# path list. Never an existence test. The source that answered is printed with the counts.
# The retired `docker/gen-colcon-ignore.sh` was the third implementation of this rule until the
# owner ruling of 2026-12-15 (board task-139) removed it; the two that remain hold together by
# their printed counts, side by side in this run (step 1 vs step 6).
# Population is proved by a file test INSIDE the submodule, never by `git submodule status`, which
# prints the uninitialised form for a populated submodule in a linked worktree.
# The runner mutates the tree only when a marker is needed: the marker colcon would require cannot
# be versioned from this repository — a file inside a submodule belongs to the fork — and no
# standalone ignore generator is left to point at it either: the one that existed refused gitlink
# paths by design and was retired by owner ruling 2026-12-15 (board task-139). So where a catkin pin
# needs a marker, the runner creates it here, at build time, and never commits it, and the stamp
# consequence is owned by the root AGENTS.md: a populated tree then shows one source-level dirty
# line per MARKED submodule, ` M src/lib/<submodule>`, and those lines are those markers, not
# someone's edit. Since 2026-12-23 (board task-153) no pin in this tree needs one: the Slic3r
# gitlink pins the fork's `ros2` branch, whose root manifest is the ament package this build BUILDS,
# so the step prints DECLARED + BUILT, touches nothing, and the porcelain stays silent about the
# submodule after a run.
# The step refuses with **2 — could not ask** when a gitlink is not populated, printing the exact
# command that fixes it, rather than skipping. A step that quietly passes in the tree where its
# subject is absent is the same defect as a tool that counts a gitlink as a package: the answer
# depends on incidental tree state. It sits immediately BEFORE the build, not at the top of the run,
# so every step that was already reachable in an empty tree stays reachable.
# A gitlink whose manifest is NOT catkin is printed and, since 2026-12-23 (board task-153), the step
# names the decision: an ament root manifest at the gitlink makes it a package of this build -
# DECLARED + BUILT, unmarked - which is today's Slic3r pin. A fetched gitlink colcon indexes whose
# package nobody wants built is a decision to write down here, not one to leave to colcon.
# (Dated: the production recipes used to carry the same list in their fetch stage - a named audit
# RUN that failed the IMAGE build naming any fetched gitlink neither marked nor built in its own
# stage - removed 2026-12-23 by owner ruling, board task-154, "useless check". What still guards
# the list: THIS step, at the tree the pin actually stands in; step 5's recipe-structure check of
# the delete-vs-build ordering in each recipe; and recipe review.)
#
# Steps 1, 2 and 8 are the ones TEAM.md §2.2 already named, in the same positions: the
# manifest check and the package-state census BEFORE the build, the package-state check AFTER
# it. Step 2 and step 8 are the same instrument seen twice — once before the build is paid
# for, once after it — because the round record's census line must come from the tree, not
# from memory. Step 8 is the one nothing used to run before this runner existed; so did the
# census pair, until the owner ruling of 2026-12-21 moved it out of the repository (board
# task-150) — which is also why the map row above is now an era note instead of a step.
#
# Step 4 is task-186's, and its position is the point. At `6b31e04` the recipe in the tree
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
# /opt/ros/jazzy/setup.bash. Override the entrypoint and step 7 dies with 127 /
# "Could not find ament_cmake" — that is an environment fault, not a code fault, and the
# line below says which. Native amd64 on this host (§4.5); the header prints the arch so
# the evidence names what it measured.
#
# Usage (from the host, under the guard):
#   docker run --rm --platform linux/amd64 -v $WS/wt/<tree>:/ws <image> \
#     bash -lc 'cd /ws && ./docker/branch-check.sh'
# (the runner reads nothing outside the tree it is pointed at — no host-data mount is needed.
#  The canonical line is owned by root AGENTS.md.)
#
# WHICH IMAGE step 4 compares against — and why no id is written in this file
# TEAM.md §1.3 carries no image id on purpose: ids change on every rebuild and a stale id in
# a contract is worse than no id. So the image is an **argument**:
#   docker run --rm --platform linux/amd64 -v $WS/wt/<tree>:/ws <image> \
#     bash -lc 'cd /ws && ./docker/branch-check.sh --image <the ref you just ran>'
# Inside the container there is no docker, so with `--image` named the step says so and
# inspects **the environment it is running in** — which is the image the build is about to
# use — printing a fingerprint of the installed-package set instead of an id (an image id is
# not readable from inside a container). Run the tool itself on the host with `--image <ref>`
# and it prints the id it inspected; the two measurements carry the same fingerprint.
# **Omitting `--image` is not a skip:** step 4 still runs, still prints both examined counts,
# and can still stop the run.
#
# BUILD MODE — COLD vs CACHED (board task-166, 2026-12-28; TEAM.md §2.3 BUILD DISCIPLINE,
# owner role-split order 2026-12-28: "cold chain builds are done only by devops. developer
# always must use build with colcon build cache")
# The runner has TWO modes and prints which one it is running, in the first lines of every log:
#   default (COLD)    -> 'COLD chain — merge-grade proof (CCACHE_DISABLE=1)'
#   CHAIN_CACHED=1    -> 'CACHED chain — dev-loop self-check, NOT merge-grade cold proof'
# A cold run is the merge-grade proof and is a DEVOPS/lead action; it passes NO compiler-launcher
# args, so structurally it never consults ccache — and it is still spawned with CCACHE_DISABLE=1
# in the environment (clause (6)) as defense-in-depth; the COLD banner line is followed by a
# probe of what the environment actually carries, and a WARNING when that probe contradicts the
# banner's claim. A cached run is the developer's self-check: step 7 passes
# `-DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache` and prints ccache
# stats around the build so the hit-rate is measurable, not assumed. Eight steps, same own
# counts, same exit rule, in BOTH modes — caching changes how step 7 compiles, never what the
# chain asks the tree. A code task may NOT self-merge quoting only a cached run: the cold proof
# for the merge SHA comes from devops (image/pair-round build or a named cold-check).
# CHAIN_CACHED is an ENVIRONMENT switch, not a flag: this file never reads or obeys any env var
# more than today's did, and the mode always names itself in the log.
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
      echo "Run it inside the ROS 2 dev image. --image names the image step 4 compares the"
      echo "recipe against; inside a container the step inspects the container it runs in."
      echo "Build mode is an environment switch: CHAIN_CACHED=1 selects the CACHED dev-loop"
      echo "self-check (ccache launcher at step 7, stats printed); the default is the COLD"
      echo "merge-grade proof, spawned with CCACHE_DISABLE=1 (TEAM.md §2.3). Every run prints"
      echo "its mode banner. See the BUILD MODE header block."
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
printf '== step 4 image argument: %s\n' \
  "${IMAGE:-none — step 4 inspects the image this run is executing in}"

# --- build mode banner (see the BUILD MODE header block; mode always names itself) ---
CHAIN_MODE=COLD
if [ "${CHAIN_CACHED:-}" = "1" ]; then CHAIN_MODE=CACHED; fi
if [ "$CHAIN_MODE" = CACHED ]; then
  printf '== CACHED chain — dev-loop self-check, NOT merge-grade cold proof\n'
  if command -v ccache >/dev/null 2>&1; then
    printf '== ccache=%s  CCACHE_DIR=%s  CCACHE_MAXSIZE=%s  CCACHE_BASEDIR=%s\n' \
      "$(ccache --version 2>/dev/null | head -1)" \
      "${CCACHE_DIR:-<default ~/.cache/ccache>}" "${CCACHE_MAXSIZE:-<unset>}" "${CCACHE_BASEDIR:-<unset>}"
  else
    printf '== WARNING: CHAIN_CACHED=1 but no ccache in this image — step 7 will still pass the\n'
    printf '   launcher args and colcon will FAIL at compiler selection. Rebuild the dev pin from\n'
    printf '   docker/dev/Dockerfile (task-166 added ccache); a cached chain in an image without\n'
    printf '   ccache is an environment fault, not a code fault.\n'
  fi
else
  printf '== COLD chain — merge-grade proof (CCACHE_DISABLE=1)\n'
  if command -v ccache >/dev/null 2>&1 && [ "${CCACHE_DISABLE:-}" != "1" ]; then
    printf '== WARNING: this image carries ccache but CCACHE_DISABLE is not set to 1. Step 7 below\n'
    printf '   passes no launcher args so THIS run still never consults ccache (structural guarantee),\n'
    printf '   but TEAM.md §2.3 clause (6) wants the flag set in the spawn env of every cold proof.\n'
  fi
fi

# ---------------------------------------------------------------------------------------
# Step 6 — every gitlink this tree declares: populated, and what the build does with its manifest
# ---------------------------------------------------------------------------------------
# The gitlink set: the index is the authority, .gitmodules is the fallback. Same rule, same
# fallback, same printed source as tools/gitlinks.py — two instruments reading one rule is what
# keeps their counts comparable (the retired docker/gen-colcon-ignore.sh was the third until the
# owner ruling of 2026-12-15, board task-139).
GITLINKS=()
if gitlink_index=$(git ls-files -s 2>/dev/null); then
  while IFS= read -r g; do [ -n "$g" ] && GITLINKS+=("$g"); done \
    < <(printf '%s\n' "$gitlink_index" | awk -F'\t' '$1 ~ /^160000 /{print $2}')
  GITLINK_SOURCE="git index (mode 160000)"
elif [ -f .gitmodules ]; then
  # Trailing blanks only: `tr -d '[:space:]'` here also eats the newlines and collapses the list
  # into one bogus path — a trap the retired docker/gen-colcon-ignore.sh named in its own comment;
  # the warning stays where the code is.
  while IFS= read -r g; do [ -n "$g" ] && GITLINKS+=("$g"); done \
    < <(sed -n 's/^[[:space:]]*path[[:space:]]*=[[:space:]]*//p' .gitmodules | sed 's/[[:space:]]*$//')
  GITLINK_SOURCE=".gitmodules (the git index is not readable from here)"
else
  GITLINK_SOURCE="nothing - no readable git index and no .gitmodules in this tree"
fi

# Population, proved by a file test inside the submodule. For src/lib/Slic3r the test still names
# src/CMakeLists.txt — a subdirectory its OWN root CMakeLists add_subdirectory()s into the build, and
# until 2026-12-23 the same file the deleted workspace wrapper (src/lib/slic3r_wrapper/CMakeLists.txt)
# checked as SLIC3R_VENDORED_DIR — so the runner and the package cannot disagree about what
# "populated" means. For any other gitlink the test is the general one: the directory holds entries.
# `git submodule status` is not used anywhere here — in a linked worktree it prints the
# uninitialised form for a submodule that IS populated.
populated_test () {          # 0 = populated, 1 = empty
  local g="$1"
  if [ "$g" = "src/lib/Slic3r" ]; then
    [ -f "$g/src/CMakeLists.txt" ]
  else
    [ -n "$(ls -A "$g" 2>/dev/null)" ]
  fi
}

# The same catkin classification the retired docker/gen-colcon-ignore.sh applied (retired
# 2026-12-15, owner ruling; this block is now its live restatement): <build_type>catkin</build_type>,
# or no <build_type> at all with <buildtool_depend>catkin</buildtool_depend>.
manifest_is_catkin () {
  local manifest="$1" build_type
  build_type=$(sed -n 's:.*<build_type>[[:space:]]*\([^<]*\)[[:space:]]*</build_type>.*:\1:p' "$manifest" | head -1 | tr -d '[:space:]')
  if [ -n "$build_type" ]; then
    [ "$build_type" = "catkin" ]
  else
    grep -qE '<buildtool_depend>[[:space:]]*catkin[[:space:]]*</buildtool_depend>' "$manifest"
  fi
}

submodule_precondition () {
  if [ "$GITLINK_SOURCE" = "nothing - no readable git index and no .gitmodules in this tree" ]; then
    printf 'CANNOT ASK: this tree declares no gitlink set — the git index is unreadable from here and there is no .gitmodules to fall back on.\n'
    printf 'Exit 2 = could not ask. It is no verdict on the code.\n'
    return 2
  fi
  local gitlink_list="" g
  for g in "${GITLINKS[@]}"; do gitlink_list="$gitlink_list $g"; done
  printf '== gitlinks examined (source of the rule): %d%s\n' "${#GITLINKS[@]}" "$gitlink_list"
  local marked=0 unmarked=0
  for g in "${GITLINKS[@]}"; do
    if ! populated_test "$g"; then
      printf 'SUBMODULE NOT POPULATED: %s is a gitlink (.gitmodules) and is empty in this tree.\n' "$g"
      printf 'The build cannot answer for a tree whose submodules are half-fetched: fetched and unignored, a\n'
      printf 'submodule hands its own manifest to colcon; unfetched, it hands nothing. Since 2026-12-23\n'
      printf '(task-153) the src/lib/Slic3r root manifest IS a package of this build, so the package-state\n'
      printf 'census (steps 2 and 8) goes red first - its row is absent - and the build itself would fail at\n'
      printf 'the coverage planner'"'"'s find_package(slic3r_wrapper). (Dated era: the failure used to surface\n'
      printf 'as a CMake error part-way through the deleted wrapper'"'"'s vendored-dir guard.) Run this, then\n'
      printf 're-run the runner:\n'
      printf '  git submodule update --init %s\n' "$g"
      printf 'Exit 2 = could not ask. The tree cannot answer the build question; it is no verdict on the code.\n'
      return 2
    fi
    if [ ! -f "$g/package.xml" ]; then
      printf '  %s: populated, no ROS manifest of its own — nothing to mark\n' "$g"
      unmarked=$((unmarked+1))
      continue
    fi
    if ! manifest_is_catkin "$g/package.xml"; then
      printf '  %s: populated, its manifest is NOT catkin — DECLARED + BUILT, no marker.\n' "$g"
      printf '     Since 2026-12-23 (board task-153) this branch BUILDS the gitlink package from its own\n'
      printf '     manifest (the Slic3r pin sits on the fork'"'"'s ros2 branch for exactly that). If a future\n'
      printf '     pin is declared but NOT meant to be built, that is a decision to write down here, not\n'
      printf '     one to leave to colcon — the catkin arm below is where a marker gets created.\n'
      unmarked=$((unmarked+1))
      continue
    fi
    if [ -f "$g/COLCON_IGNORE" ]; then
      printf '  %s: populated, catkin manifest, build marker already present: %s/COLCON_IGNORE\n' "$g" "$g"
    else
      if ! : > "$g/COLCON_IGNORE"; then
        printf 'CANNOT WRITE THE BUILD MARKER: %s/COLCON_IGNORE could not be created.\n' "$g"
        printf 'Without it colcon indexes the submodule'"'"'s own manifest (%s/package.xml): a catkin\n' "$g"
        printf 'manifest gets configured and dies at find_package(catkin). The duplicate-name shape of\n'
        printf 'this failure was real for src/lib/Slic3r until 2026-12-23 — the fork'"'"'s catkin manifest and\n'
        printf 'the workspace wrapper both declared slic3r_wrapper — and board task-153 ended it by moving\n'
        printf 'the pin to the fork'"'"'s ament ros2 branch and deleting the wrapper copy.\n'
        return 2
      fi
      printf '  %s: populated, catkin manifest -> created %s/COLCON_IGNORE at build time (never committed)\n' "$g" "$g"
    fi
    marked=$((marked+1))
  done
  printf '== gitlink preconditions: %d examined, %d marked (catkin pins only, never built from their own manifest), %d not marked (declared+built, or no manifest)\n' \
    "${#GITLINKS[@]}" "$marked" "$unmarked"
  printf 'Expected tree state afterwards: each MARKED submodule shows one source-level dirty line,\n'
  printf '" M src/lib/<submodule>" — those lines are the markers, they cannot be committed from this\n'
  printf 'repository, and are not to be "cleaned" with git checkout. A gitlink this step did not mark\n'
  printf 'shows no such line: its fetched tree answers to its own commit and nobody touched it. Since\n'
  printf '2026-12-23 (task-153) the only pin this tree declares is BUILT, not marked, so after a run the\n'
  printf 'porcelain is silent about it — take the clean-tree stamp expecting that.\n'
  return 0
}

run_step 1 "check_manifests"        python3 -B tools/check_manifests.py
run_step 2 "package-state census (pre-build)" python3 -B tools/package_state.py check
run_step 3 "serial blob set (bytes + git modes)" python3 -B tools/serial_blob_check.py

RECIPE_ARGS=(--dockerfile docker/dev/Dockerfile)
if [ -n "$IMAGE" ]; then RECIPE_ARGS+=(--image "$IMAGE"); fi
run_step 4 "image recipe vs image"  python3 -B tools/image_recipe_check.py "${RECIPE_ARGS[@]}"

run_step 5 "production recipes vs configure-time sources" python3 -B tools/recipe_source_delete_check.py
run_step 6 "gitlink preconditions (all submodules: populated; catkin marked, ament built)" submodule_precondition

# Step 7, the only step the build mode touches. CACHED mode passes the compiler launcher so
# ccache actually gets consulted (the launcher is what CMake honours — installing ccache alone
# changes nothing); COLD mode passes nothing, which is the structural half of the cold proof.
# The label is identical in both modes — the env-fault hint below keys on the label, and the
# step count stays eight either way.
BUILD_ARGS=(--merge-install)
if [ "$CHAIN_MODE" = CACHED ]; then
  if command -v ccache >/dev/null 2>&1; then
    printf '\n== ccache stats BEFORE the build:\n'; ccache -s
  fi
  BUILD_ARGS+=(--cmake-args
    -DCMAKE_C_COMPILER_LAUNCHER=ccache
    -DCMAKE_CXX_COMPILER_LAUNCHER=ccache)
fi
run_step 7 "colcon build --merge-install" colcon build "${BUILD_ARGS[@]}"
if [ "$CHAIN_MODE" = CACHED ] && command -v ccache >/dev/null 2>&1; then
  printf '\n== ccache stats AFTER the build:\n'; ccache -s
fi
run_step 8 "package_state check"    python3 -B tools/package_state.py check

printf '\nBRANCH CHECK PASSED: %d steps, every one exit 0.\n' "$STEPS"
exit 0
