# mower_utils — pose converter (built), two deferred ROS 1 dev tools

**Tier: contract.** This page describes the package after its ament port (plan §15.3
rung 1). Before the port it was a catkin package excluded from the build, holding three
ROS 1 executables; the ROS 1 survey of those tools is what the deferred-tool notes below
are built from.

## What the package exposes

- **Built executable: `xbot_pose_converter`** — republishes `xbot_msgs/msg/AbsolutePose`
  as `geometry_msgs/msg/PoseWithCovarianceStamped` on `<topic>/converted`: copies
  `header` and `pose`, flattens `position.z` to `0`, and re-stamps `frame_id` from the
  `frame` parameter.
- **No library, no headers, no exported interface.** Nothing in the tree links against
  this package; the port ladder's original rationale — "other ports link against it" —
  was false, and plan §15.3's corrected ladder line records what the package actually
  holds. (An earlier revision of this page cited the ROS 1 survey page for that
  correction; the survey describes the tools and never made the claim — corrected in
  the task-259 review.)
- **Deferred from the build, sources kept visible as the porting reference:**
  `planner_test` and `ftc_planner_test`; the reasons are written in `CMakeLists.txt`.

## `xbot_pose_converter`

Parameters: `topic` — required; without it the node logs
`You need to prive a topic to convert` (the original's typo, kept verbatim) and exits 1
— measured at this branch: task-259 artifacts `raw/r2-07-node-start-no-topic.log`; exit
1, not the abort (rc 134) an uncaught rclcpp throw would give. `frame` — defaults to
the literal string `frame`, which is not a real frame, so the parameter is effectively
mandatory even though the code makes it optional.

The only consumer in this repository is the ROS 2 playback entry point
`launch/ros2/test_playback.launch.py`, which starts it twice (`converter1`,
`converter2`) to re-frame the recorded `/xbot_driver_gps/xb_pose` and
`/xbot_positioning/xb_pose` into `map`. The ROS 1 `test_playback.launch` started it the
same way with `required="true"`.

The port is faithful in the ways measured at this branch (task-259 review round,
transcripts under the task's `raw/`): same parameter names, same error string, exit 1
when `topic` is missing (`r2-07-node-start-no-topic.log`); with `topic` supplied the
node starts, stays up, and shuts down cleanly on SIGINT with exit 0
(`r2-06-node-start-with-topic.log`); and the conversion itself is verified end to end —
an `AbsolutePose` published with `position.z = 7.0` and `header.frame_id: gps` came back
on `<topic>/converted` with `z = 0.0` and `frame_id: map`
(`r2-09-roundtrip.log`). The two service includes the ROS 1 source carried without
using either (`mower_map/GetMowingAreaSrv.h`, `slic3r_coverage_planner/PlanPath.h`) are
gone — they were the reason the package could not compile in isolation, the
undeclared-dependency gap the ROS 1 survey recorded under "The dependency surface does
not match the includes". That gap is now closed.

## The deferred tools

- **`planner_test`** — pulls the mowing-area list from `mower_map_service`, plans a path
  through `slic3r_coverage_planner/plan_path`, and publishes it latched on
  `mower_logic/mowing_path`. It cannot compile on this branch: both service packages are
  still catkin and excluded (plan §15.3 rung 3), so their generated headers do not
  exist. Ruling (coordinator, 2026-12-04): defer, do not delete, do not reorder the
  ladder; rung 3 re-enables it. Defects to fix when it returns, from the ROS 1 survey:
  the `area_index` and `outline_count` parameters are read and then ignored (the request
  hard-codes `areas[0]`, `outline_count = 4`, `angle = 0`, `outline_overlap_count = 0`,
  `distance = 0.3`, `FILL_LINEAR`); `areas[0]` is indexed with no size check, an
  out-of-bounds read on an empty map; the `while(true)` loop is commented out, so it
  plans once and exits.
- **`ftc_planner_test`** — superseded in function by the nav2 controller port of
  `ftc_local_planner` (see that package's README), launched by nothing in this tree, and
  it speaks ROS 1 topic names (`/tf`, `/move_base_flex/FTCPlanner/global_point`). Not
  ported: inventing ROS 2 topic names for a tool nothing launches would create a
  contract out of nothing. Whether to delete the source is an owner decision.

## What links against it

Nothing — there is no library and no exported header. Consumers use the built
executable through launch files.

## How to build

`colcon build` builds this package on this branch since its `COLCON_IGNORE` marker was
removed; the removal is a commit of its own, because the package-state check hard-fails
on an exclusion conflict. Selectively:

```bash
colcon build --merge-install --packages-select mower_utils
```

Dependencies: `xbot_msgs` (in this workspace), `rclcpp` and `geometry_msgs` (in the ROS
2 base image). The branch runner `docker/branch-check.sh` builds it as part of the whole
tree.

## Manifest notes

`<license>TODO</license>` and the `clemens@todo.todo` maintainer are carried over
unchanged from the ROS 1 manifest: declaring a licence and a contact is the owner's
call, not the port's.

## Fixture candidate (open owner question, kept from the ROS 1 survey)

This package was the tree's candidate home for regression fixtures — `planner_test` is
the shape of a service-contract caller, and the playback graph is the shape of a
replay-and-re-derive rig. Adopting it is a build change (there is no test target to
attach a fixture to), and whether to adopt it remains an owner decision; this page
states what is here and does not choose.
