# ftc_local_planner

**TIER: contract.** This package decides how the robot actually moves along a path, and it is the one
package in the tree whose **entire reason for existing is a plugin interface that has no ROS 2 target**.
Read it as the migration surface, not as an algorithm description.

Upstream `ftc_local_planner` 1.0.1 (BSD, Clemens Elflein — `package.xml:3-7`), flattened into this repository
at `fbc1b1f`; everything after that is ours, and `git log --oneline -- src/lib/ftc_local_planner` is short
enough to read in one sitting. Two of those commits explain behaviour a rewrite will otherwise "fix" by
accident: `62c4486` *switch to base_footprint, separate 2d/3d odom* (the hard-coded frames at
[`ftc_planner.cpp:417`](src/ftc_planner.cpp#L417)) and `3079c1c` *keep moving on goal approach* (the
`WAITING_FOR_GOAL_APPROACH` state).

## Why this package is the hard one

`FTCPlanner` is a **`mbf_costmap_core::CostmapController` plugin**
([`ftc_planner.h:29`](include/ftc_local_planner/ftc_planner.h#L29)), registered two ways that must agree:
`<export><mbf_costmap_core plugin="${prefix}/mbf_plugin.xml"/></export>`
([`package.xml:43`](package.xml#L43)) and
`PLUGINLIB_EXPORT_CLASS(ftc_local_planner::FTCPlanner, mbf_costmap_core::CostmapController)`
([`ftc_planner.cpp:7`](src/ftc_planner.cpp#L7)). The XML names the base class explicitly
([`mbf_plugin.xml:2`](mbf_plugin.xml#L2)).

`mbf_costmap_core` and `mbf_costmap_nav` are **released for no ROS 2 distro**. The ROS 2 `move_base_flex`
port (`naturerobots/move_base_flex`, branch `ros2`, release `1.2.1-1`) ships only the abstract and simple
variants — not the costmap ones. So there is no "keep FTC, port it" path: the class has to become a
**`nav2_core::Controller` plugin**, and every method below has to be re-expressed against a different
interface. Neither `mbf_costmap_core` nor `move_base_flex` is vendored here — `git ls-files | grep -i mbf`
returns only our own `mbf_plugin.xml` and a debug launch, so the base class is a system dependency we do not
control.

### The five methods that are the whole migration surface

| method | our signature | line | what Nav2 changes |
|---|---|---|---|
| `initialize` | `(std::string name, tf2_ros::Buffer*, costmap_2d::Costmap2DROS*)` | [`:161`](include/ftc_local_planner/ftc_planner.h#L161) | Nav2 hands a `Node*`, a costmap layer and a lifecycle — the `dynamic_reconfigure` server built inside it has **no ROS 2 equivalent** |
| `setPlan` | `(const std::vector<PoseStamped>&) -> bool` | [`:159`](include/ftc_local_planner/ftc_planner.h#L159) | same idea, `nav_msgs::msg::Path` |
| `computeVelocityCommands` | `(pose, velocity, cmd_vel, std::string& message) -> uint32_t` | [`:165-167`](include/ftc_local_planner/ftc_planner.h#L165) | **the biggest break.** The `uint32_t` is an MBF result code and `message` is an MBF out-param; Nav2's `computeControl` returns a `Twist` and reports failure differently |
| `isGoalReached` | `(double dist_tolerance, double angle_tolerance) -> bool` | [`:169`](include/ftc_local_planner/ftc_planner.h#L169) | Nav2 has no such hook; goal acceptance moves to the navigator |
| `cancel` | `() -> bool` | [`:171`](include/ftc_local_planner/ftc_planner.h#L171) | Nav2 uses lifecycle / action preemption |

The result codes are ours to translate: `RET_SUCCESS 0`, `RET_COLLISION 104`, `RET_BLOCKED 109`
([`:9-11`](src/ftc_planner.cpp#L9)). `RET_BLOCKED` is returned when the obstacle check trips
([`:182-188`](src/ftc_planner.cpp#L182)); `RET_COLLISION` when the planner has already latched `is_crashed`
([`:156-161`](src/ftc_planner.cpp#L156), [`:193-198`](src/ftc_planner.cpp#L193)). MBF turns those into the
ExePath action result, and `mower_logic` reads that state — see the `mower_logic` page rather than
re-deriving it here.

## One class, two live instances

`params/move_base_flex.yaml` loads the **same class twice**
([`:5-9`](../../open_mower/params/move_base_flex.yaml#L5)):

```yaml
controllers:
  - name: FTCPlanner          # mowing / navigation
    type: ftc_local_planner/FTCPlanner
  - name: DockingFTCPlanner   # dock approach and leave
    type: ftc_local_planner/FTCPlanner
```

Each instance gets its own private node handle `~/<name>`
([`ftc_planner.cpp:22`](src/ftc_planner.cpp#L22)), so each has **its own** `dynamic_reconfigure` server, its
own `planner_get_progress` service and its own topic set under `/move_base_flex/<name>/`. They are tuned
differently and deliberately: docking drives backwards (`forward_only: false`,
[`docking_ftc_local_planner.yaml:6`](../../open_mower/params/docking_ftc_local_planner.yaml#L6)) at
`0.6 m/s` to a `0.1 m` goal, mowing is forward-only at `1.0 m/s` to `0.2 m`
([`mower_ftc_local_planner.yaml:5,42,45`](../../open_mower/params/mower_ftc_local_planner.yaml#L5)).

Note the asymmetry that is easy to miss: the docking file sets `oscillation_recovery: false`
([`docking_ftc_local_planner.yaml:4`](../../open_mower/params/docking_ftc_local_planner.yaml#L4)) and the
mowing file **omits the key**, so mowing keeps the `.cfg` default `True`
([`cfg/FTCPlanner.cfg:45-47`](cfg/FTCPlanner.cfg#L45)). Two instances of one class, different recovery
behaviour, and the difference is an omission rather than a statement.

`mower_logic` calls the controller **by name** in every path action: `FTCPlanner`
([`MowingBehavior.cpp:417,532`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L417),
[`DockingBehavior.cpp:101,126`](../../mower_logic/src/mower_logic/behaviors/DockingBehavior.cpp#L101),
[`DebugBehavior.cpp:182`](../../mower_logic/src/mower_logic/behaviors/DebugBehavior.cpp#L182)) and
`DockingFTCPlanner` ([`DockingBehavior.cpp:162`](../../mower_logic/src/mower_logic/behaviors/DockingBehavior.cpp#L162),
[`UndockingBehavior.cpp:103`](../../mower_logic/src/mower_logic/behaviors/UndockingBehavior.cpp#L103)).
Those strings are a contract: renaming an instance silently falls back to the default controller.

## ROS surface

The plugin **subscribes to nothing**. It is called by `mbf_costmap_nav`
([`_move_base.launch:12`](../../open_mower/launch/include/_move_base.launch#L12), which remaps its
`cmd_vel` to `/nav_vel` at [`:13`](../../open_mower/launch/include/_move_base.launch#L13)); pose and
velocity arrive as arguments, and the costmap and tf buffer are handed in at `initialize`
([`ftc_planner.cpp:31-33`](src/ftc_planner.cpp#L31)).

| published | type | line | note |
|---|---|---|---|
| `global_point` | `PoseStamped` | [`:27`](src/ftc_planner.cpp#L27) | the control point — what rviz and `ftc_planner_test` watch |
| `global_plan` | `nav_msgs/Path` | [`:28`](src/ftc_planner.cpp#L28) | **latched** (`advertise(…, 1, true)`) — the ROS analogue of a retained MQTT message; `xbot_monitoring` subscribes to both instances ([`xbot_monitoring` page](../xbot_monitoring/README.md)) |
| `costmap_marker` | `visualization_msgs/Marker` | [`:29`](src/ftc_planner.cpp#L29) | obstacle debug, only when `debug_obstacle` |
| `debug_pid` | `ftc_local_planner/PID` | [`:46`](src/ftc_planner.cpp#L46) | **latched**, and advertised only if `debug_pid` is true at `initialize` time ([`:44-47`](src/ftc_planner.cpp#L44)) — both production files set it `true` |

| service | line | caller |
|---|---|---|
| `planner_get_progress` (`srv/PlannerGetProgress.srv`, one `uint32 index`) | [`:24-25`](src/ftc_planner.cpp#L24), handler [`:559-563`](src/ftc_planner.cpp#L559) | `mower_logic` — client on **`/move_base_flex/FTCPlanner/planner_get_progress`** ([`mower_logic.cpp:1009`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1009)), used by mowing's checkpoint logic ([`MowingBehavior.cpp:313`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L313)); the digest/checkpoint semantics are on the `mower_logic` page |

The service name is hard-coded to the **mowing** instance. `DockingFTCPlanner` has one too, and nothing calls
it.

## The parameter surface — 35 parameters, not 3

`cfg/FTCPlanner.cfg` defines **35 parameters: five named groups plus three ungrouped ones at the top level**
([`:7-13`](cfg/FTCPlanner.cfg#L7) ControlPoint 6, [`:15-27`](cfg/FTCPlanner.cfg#L15) PID 12,
[`:29-35`](cfg/FTCPlanner.cfg#L29) Robot 6, [`:44-50`](cfg/FTCPlanner.cfg#L44) recovery 4,
[`:53-57`](cfg/FTCPlanner.cfg#L53) obstacles 4, and the ungrouped `forward_only` / `restore_defaults` /
`debug_pid` at [`:39-41`](cfg/FTCPlanner.cfg#L39)). It is the second-largest `dynamic_reconfigure` surface in
the tree after `MowerLogic.cfg` (61). **This is the count that moved the migration baseline:** the figure in
`team/research/ros2-migration.md` was "102 parameters across 7 `.cfg` files", which counted this file as 3.
The correct total is **134**, and 35 of them are here — so the `M0.2` config fixture targets 134 names and
defaults, not 102.

**Which file is actually live.** `_move_base.launch` loads
`mower_ftc_local_planner.yaml` and `docking_ftc_local_planner.yaml`
([`:19-20`](../../open_mower/launch/include/_move_base.launch#L19)). **`params/ftc_local_planner.yaml` and
`params/sim_ftc_local_planner.yaml` are loaded by nothing** — they are upstream leftovers with different
tuning (`kp_lon 4.0`, `speed_fast 0.4`, `goal_timeout 20.0` vs the live `1.0`, `0.6`, `20.0`). Editing them
changes nothing, and the sim uses the same live files as the robot. This is the single most likely way to
waste an afternoon on this package.

The live mowing file also carries a **commented-out alternative PID tuning block** labelled `#Claude`
([`mower_ftc_local_planner.yaml:26-38`](../../open_mower/params/mower_ftc_local_planner.yaml#L26)). It is
inert, but it sits in a production parameter file with no date, no reason and no record of whether it was
tried. The live values are the uncommented ones at [`:11-24`](../../open_mower/params/mower_ftc_local_planner.yaml#L11).
Nobody should "clean that up" as a drive-by: the commented numbers may be the only record of a tuning
attempt.

Two production values change the contract, not just the feel:

- **`check_obstacles: false` in both production instances**
  ([`mower_ftc_local_planner.yaml:3`](../../open_mower/params/mower_ftc_local_planner.yaml#L3),
  [`docking_ftc_local_planner.yaml:3`](../../open_mower/params/docking_ftc_local_planner.yaml#L3)) — while the
  `.cfg` **default is `True`** ([`cfg/FTCPlanner.cfg:54`](cfg/FTCPlanner.cfg#L54)). Production turns it off
  deliberately, in both files. So the whole obstacle path — footprint check, lookahead check, `RET_BLOCKED` —
  is **dead as shipped** ([`ftc_planner.cpp:573-576`](src/ftc_planner.cpp#L573)). A reader who looks only at
  the parameter generator will assume the collision path is live; it is not. Obstacle avoidance lives in the
  costmap layers, not here, and a rewrite that "restores" the obstacle check is a behaviour change.
- **`forward_only: true` for mowing** ([`:5`](../../open_mower/params/mower_ftc_local_planner.yaml#L5)):
  a negative longitudinal command is clamped to zero
  ([`ftc_planner.cpp:479-480`](src/ftc_planner.cpp#L479)), and when reversing *is* allowed the lateral error
  is **sign-flipped** ([`:489-491`](src/ftc_planner.cpp#L489)) — a coupling between the two files that is
  nowhere commented.

`restore_defaults: true` on the reconfigure server replaces the whole config with the `.cfg` defaults
([`ftc_planner.cpp:57-61`](src/ftc_planner.cpp#L57)) — a live "reset the tuning" button reachable from
`rqt_reconfigure`, with no confirmation.

## The geometric model, in the terms a rewrite must match

FTC is **not** a trajectory optimiser. It slides a *control point* along the global path at a bounded speed
and feeds the **offset between that point and the robot** into three PID controllers.

1. `setPlan` resets state to `PRE_ROTATE`, **appends a duplicate of the last pose**
   ([`:96`](src/ftc_planner.cpp#L96)) and copies the previous pose's orientation onto the second-to-last
   ([`:98`](src/ftc_planner.cpp#L98)) so the final rotation is driven by position, not by a path orientation.
   A plan with fewer than 3 poses is rejected by setting `FINISHED` and warning
   ([`:104-107`](src/ftc_planner.cpp#L104)). Note the published `global_plan` carries the **original** poses
   (`path.poses = plan`, [`:100`](src/ftc_planner.cpp#L100)), so what the app draws is not exactly what the
   planner follows.
2. A state machine ([`:218-293`](src/ftc_planner.cpp#L218), enum at
   [`ftc_planner.h:32-39`](include/ftc_local_planner/ftc_planner.h#L32)) walks
   `PRE_ROTATE → FOLLOWING → WAITING_FOR_GOAL_APPROACH → POST_ROTATE → FINISHED`. Each transition and its
   failure path is a parameter: `PRE_ROTATE` gives up after `goal_timeout` and latches a crash
   ([`:224-229`](src/ftc_planner.cpp#L224)); `FOLLOWING` declares a crash if the robot drifts further than
   `max_follow_distance` from the path ([`:239-246`](src/ftc_planner.cpp#L239)) — this is the "the mower
   stopped and sulked" mechanism; `WAITING_FOR_GOAL_APPROACH` tries the final rotation anyway after
   `goal_timeout` ([`:259-263`](src/ftc_planner.cpp#L259)).
3. The control point advances by `dt × current_movement_speed`, ramped toward `speed_fast` or `speed_slow`
   by `acceleration` ([`:306-333`](src/ftc_planner.cpp#L306)); `speed_fast` needs a straight run of
   `speed_fast_threshold` measured with a `speed_fast_threshold_angle` straightness test
   ([`distanceLookahead`, `:124-145`](src/ftc_planner.cpp#L124)). Angular advance is capped by
   `speed_angular` — in **degrees per second** ([`:333`](src/ftc_planner.cpp#L333)). Duplicate path points
   are skipped with a warning ([`:349-354`](src/ftc_planner.cpp#L349)).
4. The control point is transformed into the robot frame with a hard-coded `base_footprint` ← `map` lookup
   ([`:417`](src/ftc_planner.cpp#L417), frame names not parameters — see
   `git log --oneline -- src/lib/ftc_local_planner` commit `62c4486` "switch to base_footprint"); its
   `x`, `y`, `yaw` become the longitudinal, lateral and angle errors
   ([`:431-433`](src/ftc_planner.cpp#L431)).
5. Three PIDs (lon, lat+ang combined while following, ang-only while rotating) with anti-windup clamps
   `ki_*_max` ([`:449-465`](src/ftc_planner.cpp#L449)) produce `cmd_vel`, clamped to `max_cmd_vel_speed` /
   `max_cmd_vel_ang` ([`:482-487`](src/ftc_planner.cpp#L482),
   [`:502-506`](src/ftc_planner.cpp#L502)). While rotating, oscillation detection can force a full-speed
   turn in the current direction as the only recovery behaviour ([`:519-524`](src/ftc_planner.cpp#L519),
   [`checkOscillation`, `:637-682`](src/ftc_planner.cpp#L637), `FailureDetector` in
   [`recovery_behaviors.h:60-98`](include/ftc_local_planner/recovery_behaviors.h#L60)).

**`dt` is wall-clock difference between calls**
([`:152-154`](src/ftc_planner.cpp#L152)) and `move_base_flex` is configured with
`controller_frequency: 1.0` ([`move_base_flex.yaml:12`](../../open_mower/params/move_base_flex.yaml#L12)).
So this controller runs at **1 Hz** and its derivative terms are differences over ~1 s. Any rewrite that
raises the controller frequency changes the meaning of every `kd_*` value.

## Goal acceptance — the tolerances you think are in force are not

`MowingBehavior` asks for 5° and 0.2 m, `tolerance_from_action = true`, controller `FTCPlanner`
([`MowingBehavior.cpp:529-532`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L529)).
Those numbers reach our plugin as arguments of `isGoalReached` — and **the implementation ignores both**:

```cpp
bool FTCPlanner::isGoalReached(double dist_tolerance, double angle_tolerance)
{
    return current_state == FINISHED && !is_crashed;
}
```
([`:205-208`](src/ftc_planner.cpp#L205)).

What actually decides arrival is the state machine, using the **config** values
`max_goal_distance_error` and `max_goal_angle_error`
([`:264-268`](src/ftc_planner.cpp#L264), [`:278-282`](src/ftc_planner.cpp#L278)) — which in production are
**20° / 0.2 m** for mowing ([`mower_ftc_local_planner.yaml:44-45`](../../open_mower/params/mower_ftc_local_planner.yaml#L44))
and **20° / 0.1 m** for docking
([`docking_ftc_local_planner.yaml:23-24`](../../open_mower/params/docking_ftc_local_planner.yaml#L23)).
The 0.2 m coincidence makes the bug invisible. A Nav2 rewrite that faithfully honours the action's 5° will
be **stricter than the mower is today** and will time out on goals it currently completes. If the intent is
5°, the fix is the parameter, not the plugin — and that is an owner decision, not a migration detail.

## Change hazards

1. **`CMakeLists.txt:83` installs `blp_plugin.xml`, and that file does not exist** — the package ships
   `mbf_plugin.xml` ([`CMakeLists.txt:83`](CMakeLists.txt#L83) vs
   [`package.xml:43`](package.xml#L43)). The name is a leftover from the upstream `nav_core` era. The plugin
   XML is therefore covered by no install rule; whether the plugin resolves depends on the build layout, and
   it is exactly the kind of thing that fails at runtime rather than at compile time. **Not verified as a
   runtime failure** — it needs a build, and the build lock is not mine. Fix it while doing the Nav2 port, do
   not "improve" it blind here.
2. **`nav_core` is declared and included but unused.** `package.xml:14,33` and
   [`CMakeLists.txt:8`](CMakeLists.txt#L8) depend on it, and
   [`ftc_planner.h:16`](include/ftc_local_planner/ftc_planner.h#L16) includes the header, but the class
   derives only from `mbf_costmap_core::CostmapController`. Drop it during the port; do not assume some
   hidden `nav_core` path is live.
3. **A `dynamic_reconfigure` server lives inside the plugin** — created at
   [`:36`](src/ftc_planner.cpp#L36), callback wired at [`:37-39`](src/ftc_planner.cpp#L37), deleted in the
   destructor ([`:115-122`](src/ftc_planner.cpp#L115)) — and `move_base_flex` loads **two instances of the
   class into one node** ([`move_base_flex.yaml:6-9`](../../open_mower/params/move_base_flex.yaml#L6)). So one
   process hosts two servers, 70 parameters, and two `~/<name>` namespaces. That is 35 parameters with no ROS
   2 equivalent, owned by a library whose lifetime is not the node's. **This is the hardest part of the
   134-parameter surface, and it is design work rather than a mechanical conversion:** Nav2 has no
   `dynamic_reconfigure`, so the port has to decide what replaces per-instance tuning — declared parameters
   plus a change callback, or a config the navigator owns and hands down — before anyone writes the plugin.
4. **Out-of-bounds read in the obstacle lookahead.** The index is clamped to `global_plan.size()` and then
   used as a subscript ([`:604-612`](src/ftc_planner.cpp#L604)); valid indices stop at `size()-1`. It is
   unreachable today only because `check_obstacles` is `false`. Anyone who enables it, or rewrites the check
   and copies the structure, inherits undefined behaviour.
5. **Frame names are hard-coded** (`base_footprint`, `map`, [`:417`](src/ftc_planner.cpp#L417)). A URDF or
   positioning change breaks this package with a tf exception, not a parameter.
6. **`progress > 1.0` warns and deliberately does not clamp**
   ([`:376-380`](src/ftc_planner.cpp#L376)) — the clamp is commented out in the source. Progress is reported
   to `mower_logic` through `planner_get_progress` as an index, so the overshoot shows up as checkpoint
   drift rather than a crash.
7. **The only test-like artifact is a manual tool.** `mower_utils`'s `ftc_planner_test`
   ([`mower_utils/CMakeLists.txt:178`](../../mower_utils/CMakeLists.txt#L178)) subscribes
   `/move_base_flex/FTCPlanner/global_point`, `/tf` and `/xbot_positioning/odom_3d_out`, recomputes the
   control-point error independently and publishes it as `test_error`
   ([`ftc_planner_test.cpp:94-98`](../../mower_utils/src/ftc_planner_test.cpp#L94)). It asserts nothing and
   is not launched anywhere — it is a second implementation of the error computation used for eyeballing, so
   it can drift out of sync with the plugin without anything noticing. The package's three executables, and
   which of them any launch file actually starts, are on
   [the `mower_utils` page](../../mower_utils/README.md).

## Open questions

Two of these are already on the board as backlog records — they are named here so the page and the board
agree, not to re-argue them:

- **Are the 5° / 0.2 m action tolerances meant to bind?** Board **`task-54`**. If they are, then
  `max_goal_angle_error: 20.0` is wrong and the plugin discarding its arguments is hiding it. This is a
  product decision, not a porting detail: today's mower accepts 20°, so a Nav2 rewrite that faithfully honours
  5° is a behaviour change and will time out on goals it currently completes.
- **Is `blp_plugin.xml` a latent install failure, or does the current build layout mask it?** Board
  **`task-55`**, which also covers the two parameter files loaded by nothing. Needs a build to answer; the
  mechanism is described above and has **not** been verified at runtime.
- Should the mowing instance keep oscillation recovery on while docking has it off, or is the omission an
  accident?
- Does anything still use the `move_base_legacy_relay` path that names `FTCPlanner` as
  `base_local_planner` ([`_move_base.launch:24-27`](../../open_mower/launch/include/_move_base.launch#L24)),
  or is that compatibility shim dead weight for the Nav2 move?
