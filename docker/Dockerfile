# ROS 2 build of the OpenMower image.
#
# OWNER RULING, 2026-12-02, that this file implements: "move to ROS 2 build. start with almost
# nothing and add packages one by one. forget about ROS1 in HW_0.1.X_ROS2 branch." Follow-ups: the
# ROS 1 sources stay in the tree but are excluded from the build, and the existing Dockerfiles are
# converted rather than new ones added. So this file has ONE build system: ament/colcon. There is no
# catkin path here and no conditional that would take one - a dual-compat branch would let a ROS 1
# build silently keep working and hide that nothing has been ported.
#
# WHAT THIS IMAGE ACTUALLY CONTAINS, AND WHY THE COUNT IS PRINTED AT BUILD TIME
# What colcon will build is asked of the tree at build time, never carried here: the dependency stage
# derives the kept-package list with `colcon list --base-paths . --paths-only` and the assemble stage
# below prints its own coverage block, so a green build can never be read as a working product and no
# header number can go false before the next merge does. (This block used to carry counts and to name
# `docker/gen-colcon-ignore.sh` as the source of the exclusion markers; the owner ruling of 2026-12-15
# (board task-139) retired that generator, and at retirement the tree held ZERO catkin manifests and
# ZERO tracked COLCON_IGNORE markers. The replacement scoping invocation was measured set-equal to the
# old `--print-kept` output, in the dev pin and in the prod base image - proof at
# team/epic/epic-1-ros2/acceptance/T139/raw/02b-colcon-list-paths-devpin.txt (and its -rosbase twin).
# A green here means: the built subset compiles.
# It does not mean the mower runs. See docker/dev/AGENTS.md for what each package IS
# (message package vs code) - a colcon count cannot say that.
#
# BUILD (this host requires the legacy builder):
#   DOCKER_BUILDKIT=0 docker build --platform linux/arm64 -f docker/Dockerfile -t striga-om:jazzy .
# DESKTOP VARIANT (task-109, team bench/interactive use — discipline in docker/AGENTS.md §Headless QA):
#   the SAME recipe through docker/Dockerfile.omdebug (this file with one line changed, see the
#   BASE_IMAGE block below):  -f docker/Dockerfile.omdebug --platform linux/amd64

# ---- BASE IMAGE PARAMETER (task-109, owner order 2026-12-11; twin's name per owner order 2026-12-15, board task-140) ----
# Owner order: "we need this image to be build from osrf/ros:jazzy-desktop-full". That re-founds the
# omdebug desktop family ON THIS RECIPE: the noetic-era omdebug recipe (the ROS 1 line's
# docker/Dockerfile.omdebug, removed from this branch by the 2026-12-15 branch audit) built from
# osrf/ros:noetic-desktop-full with the same stage structure (desktop base, fetch/slic3r/dependencies/
# assemble, plotjuggler-ros added on top), and docker/Dockerfile.omdebug ON THIS BRANCH is that shape
# translated to Jazzy — the twin of this file (formerly docker/Dockerfile.desktop-prod-ros2, renamed per
# the owner: "it is an image built on same recipe as production headless but based on full-desktop")
# with ONLY the ARG default below set to osrf/ros:jazzy-desktop-full. Same stages,
# same installs, same entrypoint contract: the desktop image then carries the SHIPPING mower install,
# not a toolchain-only derivation. The default here stays the base today's prod images were built on,
# so the shipping image is unchanged-class.
# DO NOT hand-edit the desktop file — regenerate it, then byte-compare. The twin is this file with
# (a) the ARG default below swapped and (b) ONE marked DESKTOP ADDENDUM block inserted INLINE in the
# assemble stage — a comment block plus the three name lines (ros-jazzy-ros-gz + the two
# ros-jazzy-plotjuggler…) joined to the assemble apt RUN that installs the ros-* closure. (Dated: the
# task-109 round's end-of-file addendum apt layer — "add ONLY plotjuggler via apt layer on top, one
# line" — was merged into that layer 2026-12-23 by OWNER RULING, board task-154: "plotjuggler must be
# installed before any build begin at the step where other ros packages are installed without
# additional apt-get update step". Base preprobe raw/07 stays true: desktop-full carries no
# PlotJuggler. GAZEBO FOLD (2026-12-26, owner answer O-4, board task-158): the OSRF apt-repo
# keyring/sources RUNs and the gz-harmonic name that 3a53083 added are removed — the desktop base
# already vendors the gz stack (T155 §2 pin table: gz-sim 8.11.0 + ros_gz live; OSRF's 8.16 sat
# shadowed at the pin), the twin renders headless with ZERO OSRF debs (T155 raw/24), and the fresh
# rosdep/apt-candidate leg (acceptance/T158 raw/20) resolves every ros_gz key from the desktop base
# alone. If anything ever needs OSRF-only parts, re-adding the repo is a deliberate later act.
# GAZEBO PACKAGE EXCLUSION (2026-12-26, owner answer O-4 Q4, board task-158): prod additionally
# carries `--packages-ignore mower_gazebo` on the dependencies-stage kept-list line and on the
# main-build line — the new package's manifest closes on ros_gz (exec_depends) and the headless
# image must not grow a gazebo stack it never runs; the twin SHIPS the package and carries
# neither flag. No COLCON_IGNORE is committed: the package-state census hard-fails one on a
# package the census calls built, and the tree's real exclusion mechanism is the colcon flag
# tools/recipe_source_delete_check.py parses.) Regenerate + enforce (the twin's edits are PURE
# ADDITIONS over this file EXCEPT the two mower_gazebo flags prod carries and the twin omits, so
# drift is a deletion-and-swap check against a pair normalized for those two lines):
#   regenerate: sed 's|^ARG BASE_IMAGE=.*|ARG BASE_IMAGE=osrf/ros:jazzy-desktop-full|' docker/Dockerfile
#     then insert, immediately above the assemble stage's `RUN apt-get update &&` line — the one whose
#     next line is the `$(cat /apt-install_list)` closure install, NOT the dependencies stage's update
#     (the naive first-match anchor lands there: T155 raw/17 defect, corrected) — the marked block
#     `# ---- DESKTOP ADDENDUM (inline…` … `# ---- END DESKTOP ADDENDUM ----` plus the three
#     `ros-jazzy-…` continuation name lines inside the install (task-154 round; the ros-gz name line
#     and this prose arrived with the task-158 gazebo fold) — and strip the two `--packages-ignore
#     mower_gazebo` flags from the kept-list and main-build lines (the gate seds below show the
#     exact line shapes)
#   gate A (enforcing byte-compare):
#     sed -e '/^# ---- DESKTOP ADDENDUM (inline/,/^# ---- END DESKTOP ADDENDUM ----$/d' \
#         -e '/^ *ros-jazzy-ros-gz \\$/d' \
#         -e '/^ *ros-jazzy-plotjuggler\(-ros\)\? \\$/d' \
#         -e 's|^    colcon list --base-paths . --paths-only > /kept_packages.txt|    colcon list --base-paths . --paths-only --packages-ignore mower_gazebo > /kept_packages.txt|' \
#         -e 's|^    colcon build --event-handlers console_direct+ &&|    colcon build --event-handlers console_direct+ --packages-ignore mower_gazebo \&\&|' docker/Dockerfile.omdebug \
#       | sed 's|^ARG BASE_IMAGE=.*|ARG BASE_IMAGE=docker.io/ros:jazzy-ros-base|' \
#       | diff - docker/Dockerfile   # must be EMPTY: twin = prod + ARG swap + addendum, less the two flags
#   gate B (rebuild check): ARG-sed prod + the same inserted block + the two flags stripped from the
#     two colcon lines, byte-diff vs the twin — EMPTY
#   (both gates captured by the task-154 round, acceptance/T154/raw/10; the T140-round capture of the
#    deleted-tail form is acceptance/T140/raw/02)
# (A textual include is not available here: DOCKER_BUILDKIT=0 is mandatory on this host, TEAM.md §1.2,
#  and the legacy builder has no INCLUDE directive — this generated-file + drift-diff pair is the
#  no-fork pattern that survives that.)
# Cost, named honestly: the FROM string of the prod recipe changes text (it becomes ${BASE_IMAGE}),
# so the next prod round misses the layer cache from the base stage ONCE; the recipe blob recorded in
# team/epic/epic-1-ros2/artifacts/image-pins.md (b24f25bd…) moves with this edit and is re-recorded
# there by the task-109 round.
ARG BASE_IMAGE=docker.io/ros:jazzy-ros-base
FROM ${BASE_IMAGE} AS base
ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install --yes \
    git \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep update --rosdistro $ROS_DISTRO

# First stage: the checkout plus submodules; later stages copy from it.
FROM base AS fetch

ENV DEBIAN_FRONTEND=noninteractive

COPY --link ./ /opt/open_mower_ros

WORKDIR /opt/open_mower_ros

RUN git submodule update --init --recursive

# ---- fetched gitlinks: what this recipe builds and what it excludes, named not inferred ----
# A fully-fetched tree is NOT a buildable tree on this branch. Each gitlink carries a manifest of its
# own, and this recipe has ONE build system (ament/colcon), so what the build does with each fetched
# manifest is written out below rather than inferred: a decision you can grep for is a decision, one
# you have to infer is a gap.
#   src/lib/Slic3r        the vendored fork, pinned on its `ros2` branch. Since 2026-12-23 (board
#                         task-153) its ROOT manifest IS the ament package `slic3r_wrapper` that the
#                         `slic3r` stage below builds from this very checkout - the fork's own
#                         packaging, ported back from the workspace-side ament wrapper
#                         src/lib/slic3r_wrapper, which that same commit deleted. It is still kept
#                         out of the MAIN build: the assemble stage deletes the path, because the
#                         fork's layer is consumed prebuilt from /opt/prebuilt/slic3r. Before
#                         task-153 the fork carried a catkin manifest whose <name> was ALSO
#                         `slic3r_wrapper`, colliding with that workspace wrapper, and the submodule
#                         needed a build-time COLCON_IGNORE here so colcon would not die with
#                         "Duplicate package names not supported"; collision and marker are both
#                         gone. Revival cite: git show 7f9de50:src/lib/slic3r_wrapper/CMakeLists.txt
#   (no other gitlink is declared. src/lib/ntrip_client was a gitlink pinned at upstream tag 1.3.0,
#    a catkin manifest this branch could not build, and is gone: the RTK/NTRIP client this image
#    ships is the distro deb ros-jazzy-ntrip-client, from this recipe's own rosdep closure -
#    src/open_mower/package.xml declares an <exec_depend> on ntrip_client and rosdep resolves that
#    key to the released deb. Owner decision 2026-12-05: the released package, not the submodule.)
# A build-time marker, when a future pin needs one, cannot be committed: a file inside a submodule
# belongs to the fork. And no standalone ignore generator would write one either - the retired
# docker/gen-colcon-ignore.sh skipped gitlink paths by design, and it was retired by owner ruling
# 2026-12-15 (board task-139). So if a marker were ever needed again, this stage would have to
# create it here, at build time, and it would never be versioned. No marker is needed at today's
# pin: the gitlink's own manifest is the package this recipe builds.
# (Dated: until 2026-12-23 a build-time audit RUN followed this comment - a loop over the committed
# .gitmodules path list that echoed a verdict per gitlink, failed on an unnamed one, and ended with
# an "… AUDIT COMPLETE" banner echo. The owner ruled it a "useless check" and ordered it removed
# (2026-12-23, board task-154): this stage's real work is the COPY and the fetch above, and the
# exclusion that keeps the fetched fork out of the MAIN build is the assemble-stage
# `rm -rf src/lib/Slic3r` below - a mechanism, checked on every branch run by
# tools/recipe_source_delete_check.py (runner step 5), not a printout. What the loop guaranteed
# by construction - that no fetched-but-unnamed gitlink reaches colcon unexamined - is stated
# once, honestly, here and is now carried dev-side: the runner's own gitlink step (branch-check.sh
# step 6) examines every declared gitlink at the tree the pin actually stands in, and it STAYS;
# the owner's ruling targeted the recipes, not that step. A brand-new gitlink in a recipe is
# caught by that step going red on it and by recipe review - not by a line printed inside the
# image build.)


# ---- the Slic3r layer: the vendored fork's geometry library, built once, installed to a prefix ----
# Restored 2026-12-05 by the owner's ruling that the coverage planner stays in the product, built on
# Slic3r as before. The 2026-12-02 ruling that this branch has ONE build system was a ruling about
# build systems, not permission to delete a feature: the planner's manifest is ament_cmake now, and
# the layer below is the colcon form of the ROS 1 recipe's `slic3r` stage. The layer builds the
# fork's OWN root package - the gitlink src/lib/Slic3r checked out at the pin, whose root manifest
# is the ament package slic3r_wrapper - libslic3r plus the geometry libraries the fork bundles - and
# NOT the fork's own application, which that root CMakeLists configures with EXCLUDE_FROM_ALL and
# never compiles. Nothing inside src/lib/Slic3r is edited here. (Until 2026-12-23 the layer built a
# workspace-side ament wrapper instead; board task-153 ported it into the fork and deleted the copy.
# Revival cite: git show 7f9de50:src/lib/slic3r_wrapper/CMakeLists.txt.)
FROM base AS slic3r

ENV DEBIAN_FRONTEND=noninteractive

# The submodule is FETCHED, not copied: the fetch stage ran `git submodule update --init
# --recursive`, which checks out the gitlink this branch records - src/lib/Slic3r =
# 508352aeeff683514aa5c74f713804ec046cb176 on the fork's ros2 branch, remote
# https://github.com/astrizhkin/Slic3r. The package builds at its repository-relative path; its
# root CMakeLists resolves the geometry sources under `${CMAKE_CURRENT_SOURCE_DIR}`, so the fork
# builds the same whether it stands at a workspace root or under src/lib/ (as here).
COPY --link --from=fetch /opt/open_mower_ros/src/lib/Slic3r /opt/slic3r_workspace/src/lib/Slic3r

# No ignore marker anywhere in this stage and none is needed: the stage's workspace holds exactly
# ONE manifest - the fork's own ament one. The duplicate-name collision the old fetch-stage and
# in-stage markers guarded against (the fork's catkin manifest vs the workspace-side ament wrapper,
# both named slic3r_wrapper) ended with board task-153 on 2026-12-23, when the pin moved to the
# fork's ported ros2 branch and the wrapper copy was deleted.

WORKDIR /opt/slic3r_workspace

# The layer resolves its OWN dependencies, as the ROS 1 stage did, so its apt step caches on the
# dependency list rather than on every commit. The path is the gitlink's own package dir, NOT `src`.
# (Dated origin of that scoping, kept because the transcript is the proof: until 2026-12-23 the path
# was the workspace-side wrapper package, and the whole-tree form resolved the fork's `catkin` key
# and never saw the wrapper's boost dependencies at all - rosdep does not honour COLCON_IGNORE. The
# first build attempt of this stage showed exactly that
# (raw/01-production-build-docker-Dockerfile-31ff8e72-276-devops-2026-12-05.log, Step 16/37):
# `slic3r_wrapper: Cannot locate rosdep definition for [catkin]`, then
# `0 upgraded, 0 newly installed`, then one step later
# `Could NOT find Boost (missing: Boost_INCLUDE_DIR system thread filesystem)`.)
# An empty list is not an error to apt-get - `apt-get install --yes` with no arguments prints its
# summary and exits 0 - so emptiness is checked here rather than inherited as a silent no-op that
# surfaces two steps later as a compiler error.
# Emptiness has TWO shapes and the guard names them apart (task-109, first contact during the
# BASE_IMAGE=desktop-full build): on the ros-base class an empty list meant UNSEEN (the only shape
# then) and stayed FATAL; a desktop-class base may PRE-INSTALL the wrapper's libboost-*-dev, so
# simulate has no name to print and the empty list is the SATISFIED shape. The guard distinguishes
# them by the installed fact itself (dpkg), not by the base's name - an UNSEEN shape fails on
# either class, a SATISFIED shape proceeds with a printed note.
# The layer's own apt closure, from the package's manifest. Same rule as the main build's step below:
# a key rosdep cannot resolve is fatal here rather than skipped by `-r` and discovered later as a
# missing header.
RUN rosdep install --from-paths src/lib/Slic3r --ignore-src --rosdistro ${ROS_DISTRO} -r --simulate > /rosdep-layer.txt 2> /rosdep-layer-stderr.txt ; \
    layer_unresolved=$(sed -n 's/.*Cannot locate rosdep definition for \[\([^]]*\)\].*/\1/p' /rosdep-layer.txt /rosdep-layer-stderr.txt | sort -u) ; \
    if [ -n "$layer_unresolved" ]; then echo "FATAL: rosdep cannot resolve a key the slic3r layer declares:" ; echo "$layer_unresolved" | sed 's/^/   /' ; echo "It would be silently absent and the layer would stop later at a find_package() that reads like a compiler bug. Name the rosdep key in the manifest (rosdep db | grep -i <name> finds it)." ; exit 1 ; fi ; \
    apt_install_list=$(sed --expression '1d' /rosdep-layer.txt | sort | tr -d '\n' | sed --expression 's/  apt-get install//g') && \
    echo "apt list: [$apt_install_list]" && \
    if [ -z "$apt_install_list" ]; then if dpkg-query -W -f='${Package}\n' 2>/dev/null | grep -qE '^libboost[a-z0-9.+-]*-dev$'; then echo "NOTE: SATISFIED shape of the empty list - the package's libboost-*-dev is already installed in this base, so simulate named nothing to install (see the comment above; desktop-class base, task-109)."; else echo "FATAL: rosdep resolved no system dependencies for the slic3r layer AND no libboost-*-dev is installed. The package declares libboost-*-dev, so an empty list with the deps absent means it was not seen."; exit 1; fi; fi && \
    apt-get update && apt-get install --no-install-recommends --yes $apt_install_list && \
    rm -rf /var/lib/apt/lists/*

# Installed to a prefix with a setup.bash of its own, which is what the assemble stage below sources.
# `--event-handlers console_direct+` (owner complaint 2026-12-23, board task-154: "when slic3r is
# building i don't see a stdout progress of compilation process, only stderr at the end" - during
# this stage's ~19-minute compile the core default shows no per-package progress and batches the
# stderr into the end-of-run band): console_direct+ streams each package's stdout AND stderr live,
# the same handler the main build below already carries, so every colcon stage of this recipe
# shows live compilation.
RUN bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build --event-handlers console_direct+ --merge-install --install-base /opt/prebuilt/slic3r --packages-select slic3r_wrapper"


# Dependency resolution. rosdep does NOT honour COLCON_IGNORE, so pointing it at the whole tree would
# ask it to resolve every manifest, ignored or not - the failure looks like a missing apt package and
# is actually an exclusion not being respected. rosdep is therefore scoped to exactly the packages
# colcon discovers, via `colcon list --base-paths . --paths-only` - derived from the tree at build
# time by the same discovery the build itself uses, so the dependency set and the build set cannot
# drift apart. (Until 2026-12-15 the list came from the retired marker generator's --print-kept; the
# replacement invocation was MEASURED set-equal to it at the same commit, in the dev pin and in this
# base image: team/epic/epic-1-ros2/acceptance/T139/raw/02b-colcon-list-paths-devpin.txt. In a fully-fetched tree the two rules
# coincide only while the marker touch above exists - see 02c-fetched-gitlink-boundary.txt beside it
# - which is why the named guard stays.)
# colcon writes a log/ dir into this stage's copy of the workspace; the stage is never shipped, only
# /apt-install_list leaves it, so that dirt is stage-local and harmless.
FROM fetch AS dependencies

ENV DEBIAN_FRONTEND=noninteractive

WORKDIR /opt/open_mower_ros

# The apt closure of the kept packages, derived from the manifests by rosdep - never hand-typed.
#
# A key rosdep cannot resolve is FATAL here, not skipped. `rosdep install -r` prints
#   ERROR: ... Cannot locate rosdep definition for [name]
# and then exits 0 and installs the rest, so an unresolvable key becomes a package that is silently
# absent from this image and a build that stops 20 minutes later at a find_package() that reads like a
# compiler bug. Measured at the integration tip: `mower_map` declared
# <build_depend>nlohmann-json3-dev</build_depend>, which is an apt package name, not a rosdep key; the
# key is `nlohmann-json-dev` (`rosdep resolve nlohmann-json-dev` -> `#apt nlohmann-json3-dev`). The dev
# recipe names that apt package by hand and the dev image already carries it, so the dev build never
# saw the gap: two closures, different contents, same tree.
#
# ROSDEP_ALLOWED_UNRESOLVED is the list of keys that are knowingly not resolvable, each with its
# reason below. An exception you can grep for is a decision; one you have to infer is a gap. Anything
# not on this list stops the build naming the key.
#
#   joint_state_controller - a ROS 1 controller name, declared as an <exec_depend> of src/open_mower
#     and named by params/hardware_specific/STRIGA/drive4x4.yaml; the params are unported on this
#     branch. It is recorded as an accepted gap by the launch-side gate
#     (dep_crosscheck.py, which lives in team/epic/epic-1-ros2/tools/ — outside this repository
#     since the owner ruling of 2026-12-16, board task-144). It does not stop the build - an exec_depend is
#     not needed to compile - but it is why this image carries no joint-state controller, which is a
#     runtime gap for the hardware line, not a build detail.
ENV ROSDEP_ALLOWED_UNRESOLVED="joint_state_controller"

# GAZEBO PACKAGE EXCLUSION (2026-12-26, owner answer O-4 Q4, board task-158): the kept set this
# stage rosdep-scopes excludes `mower_gazebo` — its exec_depends close on ros_gz and the headless
# image must not carry a gazebo stack it never runs (T155 §8.1: the prod closure gains gz exactly
# when the kept set includes the package; raw/20 measures the delta). The desktop twin carries
# NEITHER flag and ships the package. This comment sits in BOTH files so the drift pair stays
# byte-normalized; only the colcon lines themselves differ (BASE_IMAGE block, top: the rule and
# the gate seds). Mechanism measured, not guessed: colcon's selection flag, the form
# tools/recipe_source_delete_check.py parses for the main build — no committed COLCON_IGNORE
# (the package-state census hard-fails one on a package it lists as built).
RUN apt-get update && \
    colcon list --base-paths . --paths-only --packages-ignore mower_gazebo > /kept_packages.txt && \
    cat /kept_packages.txt && \
    rosdep install --from-paths $(cat /kept_packages.txt) --ignore-src --rosdistro ${ROS_DISTRO} -r --simulate > /rosdep-sim.txt 2> /rosdep-stderr.txt ; \
    rosdep_unresolved=$(sed -n 's/.*Cannot locate rosdep definition for \[\([^]]*\)\].*/\1/p' /rosdep-sim.txt /rosdep-stderr.txt | sort -u) ; \
    if [ -n "$rosdep_unresolved" ]; then \
      echo "rosdep could not resolve these keys:" ; echo "$rosdep_unresolved" | sed 's/^/   /' ; \
      for k in $rosdep_unresolved; do \
        case " ${ROSDEP_ALLOWED_UNRESOLVED} " in \
          *" $k "*) echo "   allowed, with the reason recorded above: $k" ;; \
          *) echo "FATAL: rosdep cannot resolve '$k', which a package this image builds declares. It would be silently absent from this image and the build would stop later at a find_package() that reads like a compiler bug. Name the rosdep key in the manifest (rosdep db | grep -i $k finds it), or add '$k' to ROSDEP_ALLOWED_UNRESOLVED in this recipe with a reason." ; exit 1 ;; \
        esac ; \
      done ; \
    fi ; \
    sed --expression '1d' /rosdep-sim.txt | sort | tr -d '\n' | sed --expression 's/  apt-get install//g' > /apt-install_list ; \
    if [ ! -s /apt-install_list ]; then echo "FATAL: the resolved apt closure of the kept packages is empty. This guard is a HEURISTIC, not a diagnosis: an empty list is also what a correct kept set produces when every system dependency it declares is already installed in the base image, so read the kept list printed above before reading this as a missing-declaration fault. It is here because apt-get install with no arguments exits 0, which would turn a kept set nobody saw into a silent no-op."; exit 1; fi ; \
    rm -rf /var/lib/apt/lists/*


FROM base AS assemble

ENV DEBIAN_FRONTEND=noninteractive

#Fetch the slic3r layer built above, this only changes if the fork's pin moves (it moved on
#2026-12-23, task-153) or the layer recipe changes
COPY --link --from=slic3r /opt/prebuilt/slic3r /opt/prebuilt/slic3r

COPY --link --from=dependencies /apt-install_list /apt-install_list
RUN cat /apt-install_list
# The closure install, in ONE apt layer: its own apt-get update serves this install and nothing else
# updates in this stage. (task-154 reflow, shell-identical: the install argument ends with a
# continuation line so the twin's inline DESKTOP ADDENDUM name lines are pure additions to this
# RUN - see the BASE_IMAGE block near the top.)
RUN apt-get update && \
    apt-get install --no-install-recommends --yes $(cat /apt-install_list) \
    && rm -rf /var/lib/apt/lists/*

COPY --link --from=fetch /opt/open_mower_ros /opt/open_mower_ros

# Deleted only now, after the slic3r stage above has already been built and installed from this tree: this deletion IS how the main build below excludes the fork's package, so nothing after this line reads or rebuilds the fork's sources.
RUN rm -rf /opt/open_mower_ros/src/lib/Slic3r

WORKDIR /opt/open_mower_ros

# The build, and the count that gives the green its meaning. The main workspace build consumes the
# Slic3r layer: sourcing the prefix puts slic3r_wrapper on CMAKE_PREFIX_PATH and AMENT_PREFIX_PATH,
# so find_package(slic3r_wrapper) in src/lib/slic3r_coverage_planner/CMakeLists.txt resolves the
# prebuilt archives instead of rebuilding them. The exclusion is the rm above: the package dir this
# build would otherwise discover is deleted first. (Until 2026-12-23 this line also carried
# --packages-ignore slic3r_wrapper, the colcon form of the ROS 1 -DCATKIN_BLACKLIST_PACKAGES: it was
# needed while a same-named wrapper dir survived in the copied tree. Board task-153 deleted that dir;
# the flag lost its subject, and a dead flag misreports which exclusion is live.)
# mower_gazebo's exclusion on the line below is the LIVE flag of this pair (2026-12-26, board
# task-158, the dependencies-stage comment above names the why and the twin's non-exclusion).
RUN bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && source /opt/prebuilt/slic3r/setup.bash && \
    colcon build --event-handlers console_direct+ --packages-ignore mower_gazebo && \
    echo '=============================================================' && \
    echo 'IMAGE BUILD COVERAGE - this is not a statement that the product works' && \
    echo 'packages in this tree, counted by colcon list (zero tracked markers; the fetched Slic3r gitlink was deleted from this stage above, not marked):' && \
    colcon list --base-paths . --paths-only | wc -l && \
    echo 'built packages:' && ls install && \
    echo 'slic3r_wrapper: NOT in that list by design - built in the slic3r stage, installed to /opt/prebuilt/slic3r, its source path deleted by this stage before this build' && \
    echo '============================================================='"

RUN echo "export OM_SOFTWARE_VERSION=$(git describe --tags || git describe --always || echo "v0.0.0")" > version_info.env

COPY ./docker/assets/rosconsole.config /config/rosconsole.config
COPY ./docker/openmower_entrypoint.sh /openmower_entrypoint.sh
RUN chmod +x /openmower_entrypoint.sh

ENTRYPOINT ["/openmower_entrypoint.sh"]
# STOPSIGNAL replaces the default stop signal SIGTERM, which this container's PID 1 discards (the entrypoint execs the launch, and the launch keeps SIGTERM at SIG_DFL); SIGINT is the signal launch does catch, so a container stop runs its own per-node ladder instead of ending in a SIGKILL at the grace deadline.
STOPSIGNAL SIGINT
# `ros2 launch <pkg> <name>` matches the name EXACTLY over the whole share dir, no extension
# appended (ros2launch/api/api.py get_share_file_path_from_package, quoted in task-236), so the
# name must be the installed file's exact name: launch/ros2/open_mower.launch.py installs as
# `open_mower.launch.py`. The bare `open_mower.launch` form reached the ROS 1 XML while task-223
# still installed it and now fails with FileNotFoundError - measured at ros2_dev @ f175945.
# Naming the right file makes the start command correct, not the graph green: the hardware
# variant still dies naming `mower_comms` (not ported), and the entrypoint sources a
# devel/setup.bash that colcon never produces - that defect is tracked as its own task.
CMD ["ros2", "launch", "open_mower", "open_mower.launch.py"]
