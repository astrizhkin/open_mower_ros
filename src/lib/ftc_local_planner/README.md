# ftc_local_planner

**TIER: contract.** This package decides how the robot actually moves along a path. **Read this line first:
the page describes the nav2 form as implemented on `task/37-ftc-nav2-controller` @ `f945467`** — every code
claim below was read at that commit (worktree `striga/wt-m41`). **That nav2 form is what `ros2_dev`
holds: task-37 was merged there at `c8334c2`, and the package is built and tested on the branch.** The
ROS 1 form (`mbf_costmap_core::CostmapController`) is what the **ROS 1 lines** hold — `HW_0.1.X` and
`HW_0.1.X_FLAT` — not this one. Build, test and harness commands for this package, each with the exit
code it was seen to return, are in [AGENTS.md](AGENTS.md). The re-parenting is the route the
owner chose (plan §11.5, option A); a dual-compat conditional is a merge blocker on the ROS 2 line
(epic §1), and `mbf_costmap_core` is released for no ROS 2 distro.

Upstream `ftc_local_planner` 1.0.1 (BSD, Clemens Elflein — `package.xml`), flattened into this repository at
`fbc1b1f`; everything after that is ours. Two history commits still explain behaviour a rewrite will
otherwise "fix" by accident: `62c4486` *switch to base_footprint, separate 2d/3d odom* and `3079c1c` *keep
moving on goal approach* (the `WAITING_FOR_GOAL_APPROACH` state). The port commits are `194fa9a` (the
re-parent) and `f945467` (harness, config, tests).

## The two plugins, and the link between them

`ftc_plugins.xml` registers both classes against one library, `ftc_nav2_plugins`; `package.xml` exports it
with `<nav2_core plugin="${prefix}/ftc_plugins.xml"/>`, and CMakeLists.txt registers it with
`pluginlib_export_plugin_description_file(nav2_core ftc_plugins.xml)`. The old `mbf_plugin.xml` and the
`blp_plugin.xml` install defect (old hazard, board `task-55`) are closed by the port.

- **`FTCPlanner`** implements the `nav2_core::Controller` lifecycle: `configure(parent, name, tf,
  costmap_ros)` / `cleanup` / `activate` / `deactivate`, `setPlan(nav_msgs::msg::Path)`,
  `computeVelocityCommands(pose, velocity, goal_checker) → TwistStamped`, `cancel()`, and
  `setSpeedLimit(double, bool)` — a pure virtual with **no ROS 1 counterpart**; here `0` means no limit and
  a percentage is relative to this plugin's own `max_cmd_vel_speed`. The export macro sits at the top of
  `src/ftc_planner.cpp` (`PLUGINLIB_EXPORT_CLASS(..., nav2_core::Controller)`).
- **`FTCGoalChecker`** implements `nav2_core::GoalChecker`. Completion is **`state == FINISHED &&
  !crashed`** — verbatim the ROS 1 `isGoalReached`, whose tolerance arguments were already ignored (plan
  §11.1). `getTolerances` returns the lowest double and `false`: nothing geometric is measured, and
  pretending otherwise would be a lie the host could act on.

**Why a registry and not a topic.** nav2 hands the goal checker only the node and the costmap — never the
controller — so the two plugins need a same-process route. `CompletionRegistry`
(`include/ftc_local_planner/completion_state.h`) is a process-local map keyed by the controller's plugin
name: the controller `acquire`s its state in `configure` and `release`s it in `cleanup`; the checker
resolves it from its `controller_name` parameter (unset is allowed only when exactly one FTC controller is
live, and says so in the log). It is deliberately **not a topic**: the checker is consulted synchronously in
the control loop and must not race a DDS delivery. It is **fail-closed**: a checker that cannot see the
controller reports *not reached* — guessing "reached" would end a mowing pass early.

**Two hazards that come with the registry:**
1. **Both classes must stay in one library.** pluginlib dlopens the same path to the same handle; split
   them into two libraries and each gets its own copy of the statics — the checker silently never sees the
   controller. `test/test_plugin_load.cpp` asserts both ids resolve through pluginlib **and** come from one
   library, precisely so this cannot regress quietly.
2. **One-cycle lag, inherent to nav2.** `controller_server` (1.3.14) asks the goal checker **before** the
   controller runs, once per cycle, so the checker sees the state left by the *previous* cycle. MBF's
   `reachedGoalCheck()` had the same ordering; it is not a defect, but a reader comparing loop traces
   should expect it. (Read from the 1.3.14 source in the task-37 census,
   `team/epic/epic-1-ros2/artifacts/m41/census-2026-12-02.md` §5.)

## Failure signalling: outcome codes became exceptions

ROS 1 returned `RET_SUCCESS / RET_COLLISION / RET_BLOCKED` to `mbf_costmap_nav`. nav2 1.3.14 has no outcome
code: `controller_server` catches `nav2_core` exceptions and maps them to `FollowPath` result codes. The
mapping chosen (written at the top of `src/ftc_planner.cpp`, and exercised by the harness):

| FTC condition | thrown | FollowPath `error_code` |
|---|---|---|
| collision in lookahead / footprint at pose (`is_crashed` latched) | `nav2_core::NoValidControl` | `NO_VALID_CONTROL` 106 |
| robot deviated past `max_follow_distance` | `nav2_core::FailedToMakeProgress` | `FAILED_TO_MAKE_PROGRESS` 105 |

Both **terminate the action**, which is what the latched `is_crashed` requires: FTC never un-latches within
a goal, so returning zero velocity instead of throwing would leave the action spinning.

## Parameters — 35 in the record, 34 declared

`cfg/FTCPlanner.cfg` is **no longer a build input** in the nav2 form (`dynamic_reconfigure` does not exist on
Jazzy); its header says so. It stays because it is the **parameter record** the config census counts, and
because `declare_parameters()` in `src/ftc_planner.cpp` transcribes its names, defaults and bounds (plan
§4b). Measured at `f945467` by the rule `\.add(` excluding `add_group` (the census rule): **35 named
parameters in 5 groups** — ControlPoint 6, PID 12, Robot 6, recovery 4, obstacles 4 — plus 3 ungrouped
(`forward_only`, `restore_defaults`, `debug_pid`). **34 are declared as ROS 2 parameters;
`restore_defaults` is dropped** (plan §11.4; a `dynamic_reconfigure` idiom with no parameter equivalent —
if a reset affordance is ever wanted, that is a separate decision, not a transcription).

Mechanics, all in `declare_parameters` / `read_parameters` / `configure`:
- **Names unchanged, prefixed by the plugin instance**: every parameter is declared on the host node as
  `<plugin_name>.<param>` (e.g. `FTCPlanner.kp_lon`), so two FTC instances in one controller server still
  have one parameter set each.
- **Bounds transcribed** from the `.cfg` via `ParameterDescriptor` ranges; booleans declared without.
- **Declaration is idempotent** (`has_parameter` guard) because `configure` can run again after
  `cleanup`.
- **Runtime writes stay supported** via `add_post_set_parameters_callback`, which re-reads the declared
  parameters into the in-memory config struct — post-set is where swapping a struct is safe (plan §4b).

The census consequence — the fixture pinned 35 discovered for this file and the file is now *not
discovered* because discovery follows `generate_dynamic_reconfigure_options()` in CMakeLists — is ruled on
in plan §11.7; the re-pin is a board task, not a silent edit.

**Which parameter files are live.** The product launch transcription
(`src/open_mower/launch/ros2/include/_move_base.launch.py`) still names `mbf_costmap_nav` — a package that
does not exist on this distro — and its own docstring says it reports the missing executables rather than
quietly launching a different robot. It loads `mower_ftc_local_planner.yaml` and
`docking_ftc_local_planner.yaml`; **`params/ftc_local_planner.yaml` and `params/sim_ftc_local_planner.yaml`
are still loaded by nothing** — upstream leftovers, and editing them changes nothing. The live mowing file
carries a commented-out `#Claude` PID block: inert, undated, possibly the only record of a tuning attempt —
do not "clean it up" as a drive-by. Both production files set `check_obstacles: false` while the `.cfg`
default is `True`: the obstacle path is **dead as shipped**, and a rewrite that "restores" the check is a
behaviour change.

## One class, two instances — still the design

The product registers the class twice (`FTCPlanner` for mowing, `DockingFTCPlanner` for dock approach), and
under nav2 the per-behaviour distinction that `tolerance_from_action` carried has exactly one native
carrier: the `FollowPath` goal's **`goal_checker_id`** (and `controller_id`). Docking drives backwards
(`forward_only: false`) at different tuning; the docking yaml sets `oscillation_recovery: false` and the
mowing yaml **omits the key**, so mowing keeps the `.cfg` default `True` — an omission, not a statement.
`mower_logic` names the instances in every path action; those strings are a contract, and renaming an
instance silently falls back to the default controller.

## ROS surface

The plugin subscribes to nothing; pose and velocity arrive as arguments to `computeVelocityCommands`, the
costmap and TF buffer are handed in at `configure`. Everything it publishes is on the **host node**,
prefixed by the plugin instance name:

| name | type | note |
|---|---|---|
| `<name>/global_point` | `geometry_msgs/PoseStamped` | the control point |
| `<name>/global_plan` | `nav_msgs/Path` | `transient_local` — the ROS 2 analogue of the old latched publish; carries the **original** poses, not the duplicated-last copy the planner follows |
| `<name>/costmap_marker` | `visualization_msgs/Marker` | only when `debug_obstacle` |
| `<name>/ftc_state` | `std_msgs/String` | **new in the port**: `state=… crashed=… index=… plan_size=…` after every decision point — what the harness and any external watcher read |
| `<name>/debug_pid` | `ftc_local_planner/PID` | advertised only if `debug_pid` at configure time; `msg/PID.msg` now uses `builtin_interfaces/Time` (the ROS 1 `time` primitive does not exist in rosidl); field names unchanged (plan §2g) |

| service | note |
|---|---|
| `<name>/planner_get_progress` (`srv/PlannerGetProgress.srv`, one `uint32 index`) | `mower_logic`'s progress read. **Index semantics unchanged: index into the path last handed to `setPlan`.** The plugin-name prefix is kept so each instance has its own service; the full ROS name now hangs off the controller-server node and is remappable. The checkpoint/digest logic is `mower_logic`'s own — see its page. |

## The geometric model — the algorithm did not change

The port re-parented the ABI; the PID / state-machine body is untouched. FTC slides a **control point**
along the global path at bounded speed and feeds the offset to that point into three PID controllers:

1. `setPlan` resets to `PRE_ROTATE`, appends a duplicate of the last pose and copies the previous pose's
   orientation onto the second-to-last, so the final rotation is driven by position. A plan with fewer than
   3 poses sets `FINISHED` and warns — which means a **2-pose path reports success without the robot
   moving** (the harness reports this as a finding, `short_path`; it is pre-existing ROS 1 behaviour,
   preserved deliberately, not fixed).
2. The state machine `PRE_ROTATE → FOLLOWING → WAITING_FOR_GOAL_APPROACH → POST_ROTATE → FINISHED` is
   parameter-gated exactly as before: `PRE_ROTATE` gives up after `goal_timeout` and latches a crash;
   `FOLLOWING` declares a crash past `max_follow_distance` (the "the mower stopped and sulked" mechanism —
   now surfaced as `FailedToMakeProgress`); `WAITING_FOR_GOAL_APPROACH` tries the final rotation anyway
   after `goal_timeout`.
3. The control point advances by `dt × current_movement_speed`, ramped by `acceleration`; `speed_fast`
   needs a straight run per `speed_fast_threshold` / `speed_fast_threshold_angle`; angular advance is capped
   by `speed_angular` in **degrees per second**.
4. The control point is transformed into the robot frame — **the frames are no longer hard-coded**:
   `update_control_point` reads `costmap_->getBaseFrameID()` / `getGlobalFrameID()` instead of the ROS 1
   `base_footprint` / `map` literals. A wrong costmap frame config now fails as a TF lookup timeout
   instead of a frame-name mismatch.
5. Three PIDs with anti-windup clamps produce the command, clamped to `max_cmd_vel_speed` /
   `max_cmd_vel_ang` and additionally to the nav2 speed limit from `setSpeedLimit`. Oscillation detection
   (`FailureDetector`, `recovery_behaviors`) is unchanged and now declares `boost` in the manifest — the
   ROS 1 manifest got boost transitively from `roscpp` and never said so.

**`dt` is wall-clock between calls, and the control frequency is now a host parameter.** The ROS 1 product
ran the controller at `controller_frequency: 1.0` (`params/move_base_flex.yaml`); the task-37 harness runs
the nav2 `controller_server` at 20 Hz. Every `kd_*` value means "difference over one cycle", so the product
frequency is an open decision for the launch task, and transcribing 1.0 or 20.0 changes the meaning of the
shipped PID values.

## Goal acceptance — the tolerances you think are in force still are not

`MowingBehavior` asks for 5° / 0.2 m with `tolerance_from_action = true`; those numbers were already
discarded by the ROS 1 plugin, and the port keeps them discarded — completion is the state machine plus the
latched crash, expressed through `FTCGoalChecker`. What actually gates arrival is `max_goal_distance_error`
/ `max_goal_angle_error` / `goal_timeout` — production values 20° / 0.2 m mowing, 20° / 0.1 m docking. The
board question whether the 5° / 0.2 m are *meant* to bind (`task-54`) is a product decision and untouched
by the port. The harness proved the custom checker is load-bearing: with nav2's `SimpleGoalChecker` the
same goal ends at **index 0 of 28 while FTC is still rotating**
(`team/epic/epic-1-ros2/artifacts/m41/evidence-f945467-2026-12-03.md` §4).

## What is proven at `f945467`, and what is not

Proven by the controller-level harness (`test/run_harness.sh`, logs in the epic's `artifacts/m41/`): the
plugin loads through pluginlib and is **selected by nav2's released `controller_server`**; a 27-pose follow
succeeds with a measured cross-track curve held against FTC's own thresholds; the controller **refuses** on
a lethal wall (`NO_VALID_CONTROL`) and on a 1.5 m lateral teleport past `max_follow_distance`
(`FAILED_TO_MAKE_PROGRESS`); the stock goal checker is shown insufficient. `colcon test`: 11 tests, 0
failures.

Not proven here: any **mowing pass** (`mower_logic` is not ported at `f945467` — no behaviour tree, no
`ExePath` client, nothing calls `planner_get_progress`); the **NavFn pick** in
`test/config/ftc_planner_server.yaml` is configured with its three reasons written down but **not
exercised** — the harness feeds `FollowPath` a path directly. The image gap (nav2 is not installed in the
ROS 2 dev image; the task-37 run apt-installed 39 debs inside the container, gone with it) belongs to the
image task.

## Change hazards

1. **One library, one process.** The controller↔checker link is process-local statics; splitting the
   plugins across libraries or hosting the checker in a different process breaks completion **silently**
   (the checker fails closed, so the symptom is an action that never finishes, not a crash).
2. **The product parameter tree is still ROS 1-shaped.** `params/move_base_flex.yaml` registers
   `global_planner/GlobalPlanner` — absent from the Jazzy index (plan §11.0) — and has no
   `ros__parameters` wrapper; the ROS 2 launch transcription passes it to a node that does not exist. The
   defect is filed on the board, not fixed here; the port's planner pick (NavFn) lives in the test config
   until the launch task decides the product tree.
3. **Frequency is a host decision** (see the `dt` note above): raising or lowering `controller_frequency`
   re-scales the meaning of every `kd_*`.
4. **`progress > 1.0` still warns and deliberately does not clamp** — the clamp is commented out in the
   source; progress reaches `mower_logic` as an index, so overshoot shows up as checkpoint drift, not a
   crash.
5. **The 2-pose path reports success without moving** (pre-existing, preserved). Anyone who "fixes" it
   changes behaviour `mower_logic` may depend on; it is recorded in the harness as `short_path`, REPORTED.
6. **`pcl_conversions` was declared and unused in the ROS 1 manifest** — removed by the port; the old
   `nav_core` dependency (declared, included, never derived from) is gone too. Do not re-add either.
7. **The out-of-bounds read in the obstacle lookahead is fixed by the port** (the ROS 1 clamp was one
   past the end; the port clamps to the last valid index, behaviour unchanged for in-range indices). The
   obstacle path itself remains dead as shipped (`check_obstacles: false` in both production files).

## Open questions

- **Are the 5° / 0.2 m action tolerances meant to bind?** Board `task-54`; unchanged by the port.
- **What frequency does the product controller server run at?** The ROS 1 value (1 Hz) and the harness
  value (20 Hz) are both defensible; the PID values were tuned at 1 Hz. Belongs to the launch/product-tree
  task alongside the `move_base_flex.yaml` defect.
- **Does the product keep two FTC instances + two goal checkers in one controller server** (the shape the
  test config proves), or one server per behaviour? The per-instance parameter prefix and the registry key
  support either; `mower_logic`'s port decides.
- `mower_utils`'s `ftc_planner_test` (a manual eyeball tool, not a test, not launched) still speaks the
  ROS 1 topic names; it is superseded in function by the package's real test suite but has not been
  removed or ported.
