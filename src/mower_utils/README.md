# mower_utils — three dev executables, one of which the playback harness depends on

**Tier: contract.** New page; there was no README here. Seven files: three sources
(`planner_test.cpp` 72, `ftc_planner_test.cpp` 143, `xbot_pose_converter.cpp` 47 — **262 lines total**),
`launch/planner_test.launch` (25), `rviz/planner_test.rviz` (280), `CMakeLists.txt`, `package.xml`.
Attribution: the two planner tools carry the header *"Created by Clemens Elflein on 22.02.22. Copyright (c)
2022 Clemens Elflein. All rights reserved."* ([`planner_test.cpp:1-4`](src/planner_test.cpp#L1),
[`xbot_pose_converter.cpp:1-4`](src/xbot_pose_converter.cpp#L1)).

**A premise correction worth recording:** this package has **three** executables, not two.
`xbot_pose_converter.cpp` is the third, and it is the only one of the three that any launch file in this
repository actually starts.

## Which of the three is wired, as this repo ships it

| executable | started by | status |
|---|---|---|
| `xbot_pose_converter` | [`test_playback.launch:10,14`](../open_mower/launch/test_playback.launch#L10) — **twice**, on two different topics | **wired**, and `required="true"` in both places |
| `planner_test` | [`launch/planner_test.launch:12-22`](launch/planner_test.launch#L12), behind `if="$(eval optenv('START_PLANNER', True))"` | wired only into its own dev launch; nothing else includes that file |
| `ftc_planner_test` | **nothing** | built ([`CMakeLists.txt:178`](CMakeLists.txt#L178)), never launched |

**None of the three is a test in any framework sense.** There is no `add_test`, no `enable_testing`, and the
`catkin_add_gtest` block is commented out ([`CMakeLists.txt:230-232`](CMakeLists.txt#L230)). They are
executables that a human runs and reads. The merged
[`ftc_local_planner` page](../lib/ftc_local_planner/README.md) already makes that point for
`ftc_planner_test` — *"It asserts nothing"* — and this page does not restate it.

## `xbot_pose_converter` — the one that is load-bearing

It converts `xbot_msgs/AbsolutePose` → `geometry_msgs/PoseWithCovarianceStamped` on `<topic>/converted`,
flattening `z` to 0 and re-stamping the frame
([`xbot_pose_converter.cpp:15-21`](src/xbot_pose_converter.cpp#L15)). It **requires** a `topic` parameter and
exits 1 without one ([`:30-33`](src/xbot_pose_converter.cpp#L30)); `frame` defaults to the literal string
`"frame"` ([`:34`](src/xbot_pose_converter.cpp#L34)) — a default `frame_id` of `"frame"` is not a real frame, so
the parameter is effectively mandatory even though the code makes it optional. The error string has a typo:
*"You need to prive a topic to convert"* ([`:31`](src/xbot_pose_converter.cpp#L31)).

**Why it matters:** [`test_playback.launch`](../open_mower/launch/test_playback.launch) is the closest thing to a
regression rig in this repository — it replays a rosbag with `--clock` and **deliberately nulls the recorded
`/tf` and both recorded odom topics** (`:7`), re-runs `xbot_positioning` over the recorded inputs under the name
`xbot_positioning_playback` ([`:28-36`](../open_mower/launch/test_playback.launch#L28)), and uses the two
converters to re-frame the recorded `/xbot_driver_gps/xb_pose` and `/xbot_positioning/xb_pose` into `map`
([`:10-17`](../open_mower/launch/test_playback.launch#L10)). Delete `xbot_pose_converter` and that launch file
fails at startup with `required="true"`.

Two things in that graph are worth knowing when a playback result is used as evidence: the playback positioning
node runs with **hand-set tuning** — `max_gps_accuracy 0.2`, `skip_gyro_calibration true`, `gyro_offset 0.01`
([`:33-35`](../open_mower/launch/test_playback.launch#L33)) — and it starts `rqt_reconfigure`
([`:38`](../open_mower/launch/test_playback.launch#L38)). **It is not the only place that does.** The same GUI is
started **ungated** by `remote_rviz.launch:3` ([`remote_rviz.launch:3`](../open_mower/launch/remote_rviz.launch#L3))
and, behind an `arg` defaulting to false, by `uss_slowdown_sim.launch:106`
([`:61,106`](../open_mower/launch/uss_slowdown_sim.launch#L61)); a fourth is commented out at
`mower_simulation/launch/_mower_simulation.launch:12`. An earlier draft of this page said playback was the only
reachable one — that was wrong, and the ungated rviz graph is the one that matters, because it starts whenever
rviz does. **None of these is a spawner:** the settled finding that **no `dynamic_reconfigure` spawner exists
anywhere in the launch tree** still holds. What changes is only that a human can change parameters at runtime from
more than one graph.

## `planner_test` — a parameter that reads as configurable and is dead

It pulls the mowing-area list from `mower_map_service`, takes the first area, plans a path through
`slic3r_coverage_planner/plan_path`, and publishes it latched on `mower_logic/mowing_path`
([`planner_test.cpp:23-27`](src/planner_test.cpp#L23)). The `slic3r_coverage_planner` page already treats it as
the second caller of that service and does not need restating.

What this page adds:

- **`area_index` and `outline_count` are read and then ignored.** They are read at
  ([`:18-19`](src/planner_test.cpp#L18)) — `outline_count` defaulting to 4 — and then the code uses a hard-coded
  `index = 0` ([`:39`](src/planner_test.cpp#L39)), `areas[0]`
  ([`:49`](src/planner_test.cpp#L49)) and `pathSrv.request.outline_count = 4`
  ([`:58`](src/planner_test.cpp#L58)). **The launch sets `outline_count` from `OM_OUTLINE_COUNT` with a default
  of 10** ([`planner_test.launch:21`](launch/planner_test.launch#L21)) — **so the environment variable has no
  effect on the request that is actually sent.** The rest of the request is hard-coded too: `angle = 0`,
  `outline_overlap_count = 0`, `distance = 0.3`, `FILL_LINEAR`
  ([`:57-63`](src/planner_test.cpp#L57)).
- **`areas[0]` is indexed with no size check** ([`:49`](src/planner_test.cpp#L49)). With an empty map — which is
  the state a fresh checkout is in — that is an out-of-bounds read on a vector, not an error return. The tool
  waits 60 s for the map services and returns 2 if they are missing
  ([`:30-37`](src/planner_test.cpp#L30)), so it is careful about the service and careless about the payload.
- The `while(true)` loop is commented out ([`:40, :70`](src/planner_test.cpp#L40)), so it plans once and exits.
- The launch also starts `mower_map_service` and `slic3r_coverage_planner` itself
  ([`:6-11`](launch/planner_test.launch#L6)) and sets `areaPerimeterTolerance 0.05`, `mapResolution 0.1`,
  `map_filename map.geojson` ([`:7-9`](launch/planner_test.launch#L7)) — the same three parameters the
  `mower_map` work records, here supplied by a dev launch rather than by the machine's `PARAMS_PATH` seam.
  `mower_logic` is commented out ([`:24`](launch/planner_test.launch#L24)).

## The dependency surface does not match the includes

`planner_test.cpp` includes `mower_map/GetMowingAreaSrv.h`, `mower_map/GetMowingAreasSrv.h` and
`slic3r_coverage_planner/PlanPath.h` ([`:5-8`](src/planner_test.cpp#L5)); `xbot_pose_converter.cpp` includes the
same two service headers ([`:6-8`](src/xbot_pose_converter.cpp#L6)) **and uses neither**. Yet
[`package.xml:51-60`](package.xml#L51) declares only `open_mower`, `roscpp`, `xbot_msgs`, `geometry_msgs` and
`ftc_local_planner` — **no `mower_map` and no `slic3r_coverage_planner`**. The build works because a catkin
workspace puts every package's include directories on the same search path, not because the dependency is
declared. **A colcon/`rosdep` port would fail here**, and this is the same class of finding as the phantom
`grid_map_filters` and the undeclared Boost use in `xbot_remote`: the manifest overstates and understates in
different places.

`package.xml:16` also says **`<license>TODO</license>`** — an undeclared licence, a different shape from the
CC BY-NC-SA mismatch recorded for `mower_msgs` but the same "the manifest is not authoritative" family.

## What a fixture would look like here

This is the only candidate home in the tree, and the two existing tools show both halves of what a fixture needs:

1. **A caller that exercises a service contract** — `planner_test` is exactly that shape: call
   `get_mowing_areas`, call `plan_path`, publish the result. Turning it into a fixture means replacing the
   hard-coded `areas[0]` / `outline_count = 4` with the parameters it already reads, and adding the size check it
   is missing.
2. **A replay graph that re-derives a result from recorded inputs** — `test_playback.launch` already does this
   for positioning. A regression fixture is that pattern with a fixed bag and an expected output, rather than a
   human watching rviz.

The 134-parameter fixture and the 31-key action-list fixture both fit pattern (1): a process that reads the
`.cfg` files and the `createAction` call sites and compares against a checked-in list. Neither fits the current
`mower_utils` build, because there is no test target to attach it to — `catkin_add_gtest` is commented out
([`CMakeLists.txt:230`](CMakeLists.txt#L230)) — so adopting this package as the harness is a build change, not
just a file drop. **Whether to adopt it or leave it is an owner decision; this page states what is here and what
it would take, and does not choose.**

**Not checked on this pass, stated as a gap:** whether CI builds this package. `.github/workflows/build-image.yaml`
exists and I did not read its build steps, so "the tool has silently rotted" is a hypothesis here, not a finding.

## ROS 2

- `xbot_pose_converter` is a 47-line topic remapper and ports trivially; it is also the one with a real consumer,
  so it is the one that must not be dropped during a port.
- `planner_test` and `ftc_planner_test` are diagnostic tools; if the fixtures land here, they should be built as
  tests rather than as a fourth and fifth executable.
- The undeclared `mower_map` / `slic3r_coverage_planner` dependencies must be fixed before a colcon build, or the
  package will fail in isolation.
