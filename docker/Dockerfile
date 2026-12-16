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
# (a) the ARG default below swapped and (b) ONE documented DESKTOP ADDENDUM block appended at the
# end (base preprobe raw/07: desktop-full carries no PlotJuggler; board rule: "add ONLY plotjuggler
# via apt layer on top, one line"). Regenerate + enforce:
#   sed 's|^ARG BASE_IMAGE=.*|ARG BASE_IMAGE=osrf/ros:jazzy-desktop-full|' docker/Dockerfile \
#     > docker/Dockerfile.omdebug                  # then append the addendum block (task-109 round)
#   sed '/^# ---- DESKTOP ADDENDUM/,$d' docker/Dockerfile.omdebug \
#     | sed 's|^ARG BASE_IMAGE=.*|ARG BASE_IMAGE=docker.io/ros:jazzy-ros-base|' \
#     | diff - docker/Dockerfile                   # must be EMPTY: twin = prod + ARG swap + addendum only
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

# ---- build-time ignore markers: every fetched submodule this branch cannot build ----
# A fully-fetched tree is NOT a buildable tree on this branch. Each gitlink carries a manifest of its
# own, and this recipe has ONE build system (ament/colcon), so colcon must never index a submodule's
# manifest directly. The exclusions are written out below rather than inferred: an exclusion you can
# grep for is a decision, one you have to infer is a gap.
#   src/lib/Slic3r        the vendored fork. Its library IS built here, but through the ament wrapper
#                         src/lib/slic3r_wrapper in the `slic3r` stage below - never from the fork's
#                         own manifest, whose <name> is ALSO `slic3r_wrapper`, which makes colcon die
#                         with "Duplicate package names not supported" before building anything.
#   (no other gitlink is declared. src/lib/ntrip_client was a gitlink pinned at upstream tag 1.3.0,
#    a catkin manifest this branch could not build, and is gone: the RTK/NTRIP client this image
#    ships is the distro deb ros-jazzy-ntrip-client, from this recipe's own rosdep closure -
#    src/open_mower/package.xml declares an <exec_depend> on ntrip_client and rosdep resolves that
#    key to the released deb. Owner decision 2026-12-05: the released package, not the submodule.)
# Such a marker cannot be committed: a file inside a submodule belongs to the fork. And no
# standalone ignore generator would write one either - the retired docker/gen-colcon-ignore.sh
# skipped gitlink paths by design (rule: a gitlink is not a package directory of this repository),
# and it was retired by owner ruling 2026-12-15 (board task-139) with that rule intact in
# tools/gitlinks.py and in the runner's gitlink step. So the recipe creates this marker here, at
# build time, and it is never versioned.
# The guard after the touches makes the list complete by construction rather than by hand-maintenance:
# a gitlink this recipe fetches but does not name fails the build naming it, instead of reaching colcon
# unexamined. The path list is the committed .gitmodules declaration, the same fallback
# tools/gitlinks.py and the runner's gitlink step use when the git index is not readable.
RUN touch /opt/open_mower_ros/src/lib/Slic3r/COLCON_IGNORE && \
    for p in $(sed -n 's/^[[:space:]]*path[[:space:]]*=[[:space:]]*//p' .gitmodules | sed 's/[[:space:]]*$//'); do \
      if test -f "/opt/open_mower_ros/$p/COLCON_IGNORE"; then \
        echo "SUBMODULE EXCLUDED FROM THE COLCON BUILD (build-time COLCON_IGNORE, never committed): $p"; \
      else \
        echo "FATAL: this recipe fetches submodule $p but neither excludes it above nor builds it in its own stage. Decide which it is: add a named touch with a reason, or add a stage that builds it. Refusing to hand it to colcon unexamined."; \
        exit 1; \
      fi; \
    done && \
    echo "SUBMODULE EXCLUSIONS COMPLETE: every gitlink declared in .gitmodules is named above or built in its own stage"


# ---- the Slic3r layer: the vendored fork's geometry library, built once, installed to a prefix ----
# Restored 2026-12-05 by the owner's ruling that the coverage planner stays in the product, built on
# Slic3r as before. The 2026-12-02 ruling that this branch has ONE build system was a ruling about
# build systems, not permission to delete a feature: the planner's manifest is ament_cmake now, and
# the layer below is the colcon form of the ROS 1 recipe's `slic3r` stage. The layer builds the
# ament wrapper src/lib/slic3r_wrapper - libslic3r plus the geometry libraries the fork bundles - and
# NOT the fork's own application, which the wrapper configures with EXCLUDE_FROM_ALL and never
# compiles. Nothing inside src/lib/Slic3r is edited here.
FROM base AS slic3r

ENV DEBIAN_FRONTEND=noninteractive

# The submodule is FETCHED, not copied: the fetch stage ran `git submodule update --init
# --recursive`, which checks out the gitlink this branch records - src/lib/Slic3r =
# 48ab075c4c114e07aa935880bcb8f5732cdb37c6, remote https://github.com/astrizhkin/Slic3r. Both
# directories land at their repository-relative layout because the wrapper resolves the fork as
# `${CMAKE_CURRENT_SOURCE_DIR}/../Slic3r` (src/lib/slic3r_wrapper/CMakeLists.txt).
COPY --link --from=fetch /opt/open_mower_ros/src/lib/Slic3r /opt/slic3r_workspace/src/lib/Slic3r
COPY --link --from=fetch /opt/open_mower_ros/src/lib/slic3r_wrapper /opt/slic3r_workspace/src/lib/slic3r_wrapper

# The fork carries its own ROS 1 wrapper manifest whose <name> is ALSO `slic3r_wrapper`. Colcon
# indexes it next to the ament wrapper and dies with "Duplicate package names not supported" before
# building anything. A COLCON_IGNORE inside a submodule belongs to the fork, so it cannot be
# committed from this repository: it is created here, at build time, and never versioned.
RUN touch /opt/slic3r_workspace/src/lib/Slic3r/COLCON_IGNORE

WORKDIR /opt/slic3r_workspace

# The layer resolves its OWN dependencies, as the ROS 1 stage did, so its apt step caches on the
# dependency list rather than on every commit. The path is the wrapper package, NOT `src`, and that
# is a measured difference from the ROS 1 shape: rosdep does not honour COLCON_IGNORE, and the fork's
# manifest carries the SAME package name as the wrapper, so the whole-tree form resolves the fork's
# `catkin` key and never sees the wrapper's boost dependencies at all. The first build attempt of this
# stage showed exactly that (raw/01-production-build-docker-Dockerfile-31ff8e72-276-devops-2026-12-05.log,
# Step 16/37): `slic3r_wrapper: Cannot locate rosdep definition for [catkin]`, then
# `0 upgraded, 0 newly installed`, then one step later
# `Could NOT find Boost (missing: Boost_INCLUDE_DIR system thread filesystem)`.
# An empty list is not an error to apt-get - `apt-get install --yes` with no arguments prints its
# summary and exits 0 - so emptiness is checked here rather than inherited as a silent no-op that
# surfaces two steps later as a compiler error.
# Emptiness has TWO shapes and the guard names them apart (task-109, first contact during the
# BASE_IMAGE=desktop-full build): on the ros-base class an empty list meant UNSEEN (the only shape
# then) and stayed FATAL; a desktop-class base may PRE-INSTALL the wrapper's libboost-*-dev, so
# simulate has no name to print and the empty list is the SATISFIED shape. The guard distinguishes
# them by the installed fact itself (dpkg), not by the base's name - an UNSEEN shape fails on
# either class, a SATISFIED shape proceeds with a printed note.
# The layer's own apt closure, from the wrapper's manifest. Same rule as the main build's step below:
# a key rosdep cannot resolve is fatal here rather than skipped by `-r` and discovered later as a
# missing header.
RUN rosdep install --from-paths src/lib/slic3r_wrapper --ignore-src --rosdistro ${ROS_DISTRO} -r --simulate > /rosdep-layer.txt 2> /rosdep-layer-stderr.txt ; \
    layer_unresolved=$(sed -n 's/.*Cannot locate rosdep definition for \[\([^]]*\)\].*/\1/p' /rosdep-layer.txt /rosdep-layer-stderr.txt | sort -u) ; \
    if [ -n "$layer_unresolved" ]; then echo "FATAL: rosdep cannot resolve a key the slic3r layer declares:" ; echo "$layer_unresolved" | sed 's/^/   /' ; echo "It would be silently absent and the layer would stop later at a find_package() that reads like a compiler bug. Name the rosdep key in the manifest (rosdep db | grep -i <name> finds it)." ; exit 1 ; fi ; \
    apt_install_list=$(sed --expression '1d' /rosdep-layer.txt | sort | tr -d '\n' | sed --expression 's/  apt-get install//g') && \
    echo "apt list: [$apt_install_list]" && \
    if [ -z "$apt_install_list" ]; then if dpkg-query -W -f='${Package}\n' 2>/dev/null | grep -qE '^libboost[a-z0-9.+-]*-dev$'; then echo "NOTE: SATISFIED shape of the empty list - the wrapper's libboost-*-dev is already installed in this base, so simulate named nothing to install (see the comment above; desktop-class base, task-109)."; else echo "FATAL: rosdep resolved no system dependencies for the slic3r layer AND no libboost-*-dev is installed. The wrapper declares libboost-*-dev, so an empty list with the deps absent means the wrapper was not seen."; exit 1; fi; fi && \
    apt-get update && apt-get install --no-install-recommends --yes $apt_install_list && \
    rm -rf /var/lib/apt/lists/*

# Installed to a prefix with a setup.bash of its own, which is what the assemble stage below sources.
RUN bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build --merge-install --install-base /opt/prebuilt/slic3r --packages-select slic3r_wrapper"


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

RUN apt-get update && \
    colcon list --base-paths . --paths-only > /kept_packages.txt && \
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

#Fetch the slic3r layer built above, this only changes if the fork or the wrapper changed (probably never)
COPY --link --from=slic3r /opt/prebuilt/slic3r /opt/prebuilt/slic3r

COPY --link --from=dependencies /apt-install_list /apt-install_list
RUN cat /apt-install_list
RUN apt-get update && \
    apt-get install --no-install-recommends --yes $(cat /apt-install_list) && \
    rm -rf /var/lib/apt/lists/*

COPY --link --from=fetch /opt/open_mower_ros /opt/open_mower_ros

# Deleted only now, after the slic3r stage above has already been built and installed from this tree: the main build below excludes the wrapper, so nothing after this line reads the fork's sources.
RUN rm -rf /opt/open_mower_ros/src/lib/Slic3r

WORKDIR /opt/open_mower_ros

# The build, and the count that gives the green its meaning. The main workspace build consumes the
# Slic3r layer: sourcing the prefix puts slic3r_wrapper on CMAKE_PREFIX_PATH and AMENT_PREFIX_PATH,
# so find_package(slic3r_wrapper) in src/lib/slic3r_coverage_planner/CMakeLists.txt resolves the
# prebuilt archives instead of rebuilding them. --packages-ignore is the colcon form of the ROS 1
# -DCATKIN_BLACKLIST_PACKAGES=slic3r_wrapper: the wrapper is built ONCE, in the slic3r stage, and the
# planner is built here against it.
RUN bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && source /opt/prebuilt/slic3r/setup.bash && \
    colcon build --packages-ignore slic3r_wrapper --event-handlers console_direct+ && \
    echo '=============================================================' && \
    echo 'IMAGE BUILD COVERAGE - this is not a statement that the product works' && \
    echo 'packages in this tree, counted by colcon list (zero tracked markers; fetched gitlinks are marker-excluded):' && \
    colcon list --base-paths . --paths-only | wc -l && \
    echo 'built packages:' && ls install && \
    echo 'slic3r_wrapper: NOT in that list by design - built in the slic3r stage, installed to /opt/prebuilt/slic3r, excluded from this build' && \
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
