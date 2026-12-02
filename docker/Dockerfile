# ROS 2 build of the OpenMower image.
#
# OWNER RULING, 2026-12-02, that this file implements: "move to ROS 2 build. start with almost
# nothing and add packages one by one. forget about ROS1 in HW_0.1.X_ROS2 branch." Follow-ups: the
# ROS 1 sources stay in the tree but are excluded from the build, and the existing Dockerfiles are
# converted rather than new ones added. So this file has ONE build system: ament/colcon. There is no
# catkin path here and no conditional that would take one - a dual-compat branch would let a ROS 1
# build silently keep working and hide that nothing has been ported.
#
# WHAT THIS IMAGE ACTUALLY CONTAINS, AND WHY THE NUMBER IS PRINTED AT BUILD TIME
# The tree holds 29 packages. 26 of them are still catkin manifests and are excluded by a generated
# COLCON_IGNORE marker in each package directory (docker/gen-colcon-ignore.sh - generated from the
# tree, never hand-typed). The build step below prints "BUILT n / EXCLUDED m / TOTAL 29" so that a
# green build can never be read as a working product. A green here means: the ported subset compiles.
# It does not mean the mower runs. See docker/dev/ros2/README.md for what each package IS
# (message package vs code) - a colcon count cannot say that.
#
# BUILD (this host requires the legacy builder):
#   DOCKER_BUILDKIT=0 docker build --platform linux/arm64 -f docker/Dockerfile -t striga-om:jazzy .

FROM docker.io/ros:jazzy-ros-base AS base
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


# ---- slic3r_coverage_planner: DEAD UNDER THIS RULING, kept visible, not deleted ----
# The old file built src/lib/Slic3r with catkin and installed it to /opt/prebuilt/slic3r so that
# slic3r_coverage_planner could link it, then blacklisted slic3r_wrapper from the main build.
# slic3r_coverage_planner is a catkin manifest, so under this ruling it is EXCLUDED from the build;
# the prebuilt stage therefore feeds nothing, and the CATKIN_BLACKLIST that went with it names a
# package colcon never sees. The stage is left commented rather than removed because the planner is a
# port target, and the related prebuilt-path defect is tracked as task-98 on the flat branch
# (deprioritised by the owner, 2026-12-01). When the planner is ported, this stage comes back as a
# colcon stage, not as this one.
#
# FROM base AS slic3r
# COPY --link --from=fetch /opt/open_mower_ros/src/lib/Slic3r /opt/slic3r_workspace/src
# WORKDIR /opt/slic3r_workspace
# RUN colcon build ...


# Dependency resolution. rosdep does NOT honour COLCON_IGNORE, so pointing it at the whole tree asks
# it to resolve 26 catkin manifests whose keys only exist for a distro we no longer build - the
# failure looks like a missing apt package and is actually an exclusion not being respected. The list
# of package directories is therefore taken from the same generator that wrote the markers, so the
# dependency set and the build set cannot drift apart.
FROM fetch AS dependencies

ENV DEBIAN_FRONTEND=noninteractive

WORKDIR /opt/open_mower_ros

RUN apt-get update && \
    bash docker/gen-colcon-ignore.sh --print-kept > /kept_packages.txt && \
    cat /kept_packages.txt && \
    rosdep install --from-paths $(cat /kept_packages.txt) --ignore-src --rosdistro ${ROS_DISTRO} -r --simulate | \
    sed --expression '1d' | sort | tr -d '\n' | sed --expression 's/  apt-get install//g' > /apt-install_list \
    && rm -rf /var/lib/apt/lists/*


FROM base AS assemble

ENV DEBIAN_FRONTEND=noninteractive

COPY --link --from=dependencies /apt-install_list /apt-install_list
RUN cat /apt-install_list
RUN apt-get update && \
    apt-get install --no-install-recommends --yes $(cat /apt-install_list) && \
    rm -rf /var/lib/apt/lists/*

COPY --link --from=fetch /opt/open_mower_ros /opt/open_mower_ros

WORKDIR /opt/open_mower_ros

# The build, and the count that gives the green its meaning.
RUN bash -c "source /opt/ros/$ROS_DISTRO/setup.bash && \
    colcon build --event-handlers console_direct+ && \
    echo '=============================================================' && \
    echo 'IMAGE BUILD COVERAGE - this is not a statement that the product works' && \
    bash docker/gen-colcon-ignore.sh | grep -E '^== (examined|excluded|kept|UNKNOWN)' && \
    echo 'built packages:' && ls install && \
    echo '============================================================='"

RUN echo "export OM_SOFTWARE_VERSION=$(git describe --tags || git describe --always || echo "v0.0.0")" > version_info.env

COPY ./docker/assets/rosconsole.config /config/rosconsole.config
COPY ./docker/openmower_entrypoint.sh /openmower_entrypoint.sh
RUN chmod +x /openmower_entrypoint.sh

ENTRYPOINT ["/openmower_entrypoint.sh"]
# The product launch tree (open_mower, mower_logic, mower_comms, ...) is still catkin and is excluded,
# so this image cannot run the mower. The old CMD was `roslaunch open_mower open_mower.launch`; it is
# replaced with a ros2 form that fails with "package not found" rather than pretending to start a
# machine that has no nodes in it. Replace it when open_mower is ported.
CMD ["ros2", "launch", "open_mower", "open_mower.launch"]
