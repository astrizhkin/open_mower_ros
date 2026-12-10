# xbot_positioning — the node that owns the map frame

**Tier: contract.** Every safety-bearing decision about where the mower is runs through this node, and wave 1 met
it from three directions (the GPS driver feeding it, `mower_logic::isGpsGood()` judging its output, the costmap
layers using its frames) without ever having a page to point at. The previous `README.md` was empty.

## What is actually here — and a size correction

The task brief counted **795 lines**. That is `src/xbot_positioning.cpp` (584) + `src/xbot_positioning_core.cpp`
(142) + `src/xbot_positioning_core.h` (69). The package is closer to **3,800 lines**, because it also carries:

- **a vendored Kalman library**: 16 headers under [`include/kalman/`](include/kalman/) (~2,135 lines) —
  `ExtendedKalmanFilter.hpp`, `SquareRootExtendedKalmanFilter.hpp`, `UnscentedKalmanFilter.hpp`, `Matrix.hpp` and
  friends;
- **the filter's models**, which are ours: [`src/SystemModel.hpp`](src/SystemModel.hpp) (281),
  [`src/PositionMeasurementModel.hpp`](src/PositionMeasurementModel.hpp) (207),
  [`src/OrientationMeasurementModel2.hpp`](src/OrientationMeasurementModel2.hpp) (192),
  [`src/SpeedMeasurementModel.hpp`](src/SpeedMeasurementModel.hpp) (114),
  [`src/OrientationMeasurementModel.hpp`](src/OrientationMeasurementModel.hpp) (84).

**Which EKF runs: the vendored one.** [`xbot_positioning_core.h:15,53`](src/xbot_positioning_core.h#L15) includes
`<kalman/ExtendedKalmanFilter.hpp>` and holds a `Kalman::ExtendedKalmanFilter<StateT> kf{}`.
**`robot_localization` is a phantom dependency**: it is declared as a `build_depend`
([`package.xml:14`](package.xml#L14)) but appears nowhere in
[`CMakeLists.txt`](CMakeLists.txt#L5) — the catkin components at `:5-13` do not list it and the only other
`find_package` is Boost ([`:16-18`](CMakeLists.txt#L16)). `serial` is likewise a `build_export_depend`
([`package.xml:22`](package.xml#L22)) in a package that never opens a port.

That distinction decides the migration cost: this is **our filter to port**, not an upstream API to track.

## The node owns the whole `map → base_link` chain — and there is no `odom` frame

The node broadcasts **two** transforms every cycle
([`xbot_positioning.cpp:268-270`](src/xbot_positioning.cpp#L268)):

| transform | parent | child | built at |
|---|---|---|---|
| 2D | `map` | `base_footprint` | [`:234-240`](src/xbot_positioning.cpp#L234) — `translation.z` hard-coded to `0` |
| 3D | `base_footprint` | `base_link` | [`:259-266`](src/xbot_positioning.cpp#L259) — `translation.z = x.z_pos()`, rotation `q_2d_to_3d` |

There is **no `odom` frame anywhere in this chain**. Nav2's costmaps, controllers and `robot_localization` all
assume `map → odom → base_link`; a port has to either invent the intermediate frame or configure Nav2 to accept a
two-frame tree. That is the single largest structural fact on this page.

The odometry topics are named as if they were wheel odometry and are not:
`odom_3d_out` carries `frame_id = "map"`, `child_frame_id = "base_link"`
([`:245-249`](src/xbot_positioning.cpp#L245)) — it is the fused estimate in the world frame. `odom_2d_out`
([`:222-229`](src/xbot_positioning.cpp#L222)) is the same estimate flattened, with the linear speed **projected by
`cos(x.pitch())`** ([`:228`](src/xbot_positioning.cpp#L228)) — so on a slope the 2D twist is not the 3D twist.

## Startup: a missing static transform kills the bringup

[`main`](src/xbot_positioning.cpp#L548) calls `findStaticTransform("base_link", "gps", antenna_offset, n)` and
**returns 1 if it fails** ([`:548-550`](src/xbot_positioning.cpp#L548)); the lookup waits 2 s
([`:497-499`](src/xbot_positioning.cpp#L497)). The node is launched with **`required="true"`**
([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)), so a missing
`base_link → gps` static transform does not degrade positioning — **it takes the whole roslaunch down**. The
antenna offset is then pushed into the filter ([`:552`](src/xbot_positioning.cpp#L552)). As this repo ships it,
that transform comes from the robot description; whether a given machine publishes it is a
running-machine question, not a repository one.

## The GPS input gate, in order

`onGpsPose` ([`:361-384`](src/xbot_positioning.cpp#L361)) rejects in four stages, and the order matters because
each stage logs at a different rate:

1. `gps_enabled` false → dropped ([`:362-365`](src/xbot_positioning.cpp#L362)). Set through the
   `set_gps_state` service.
2. **Not RTK Fixed and not RTK Float → dropped**
   ([`:368-372`](src/xbot_positioning.cpp#L368)). A plain SPS fix never reaches the filter, so a receiver that is
   reporting positions happily produces no motion estimate.
3. `position_accuracy > max_gps_accuracy` → dropped
   ([`:374-377`](src/xbot_positioning.cpp#L374)). **This test does not check `position_accuracy_valid` first** —
   a message whose accuracy field is unset (therefore `0.0`) passes the gate. The same shape as
   `mower_logic::isGpsGood()`, whose finding is owned by the `xbot_msgs` page (wave 2,
   [`../xbot_msgs/README.md`](../xbot_msgs/README.md)); the consequence here is that the *filter* also accepts the
   zero, so it is not caught downstream.
4. Acceptance requires **any one** of `pose_valid`, `motion_vector_valid`, `position_accuracy_valid`
   ([`:379-384`](src/xbot_positioning.cpp#L379)) — one valid flag is enough to let the sample through.

Then two acquisition rules that are easy to mistake for a fault:

- **A gap longer than 5 s discards the next sample** and resets the counters
  ([`:386-396`](src/xbot_positioning.cpp#L386)) — the first fix after a tunnel is thrown away by design.
- **First acquisition needs 11 consecutive inliers** (`valid_gps_samples > 10`,
  [`:412`](src/xbot_positioning.cpp#L412)), where an inlier is a fix within **2.0 m** of the previous one
  ([`:401-403`](src/xbot_positioning.cpp#L401)). The first accepted update is pushed into the filter with
  covariance **0.001** ([`:416`](src/xbot_positioning.cpp#L416)); ordinary updates use **500.0**
  ([`:427`](src/xbot_positioning.cpp#L427)). Both numbers are hard-coded.
- Updates are de-duplicated by `epoch_ms` (`msg->epoch_ms != last_pose_update_epoch`,
  [`:415,426`](src/xbot_positioning.cpp#L415)) — a re-sent epoch is silently ignored.

## Parameters: code default vs shipped value

There is **no `.cfg` file in this package at all**, so every parameter below is a plain `nh.param` read and
**none of it appears in the 134-parameter census** — this package is the clearest example of why that number is a
floor. And since **no `dynamic_reconfigure` spawner exists anywhere in the launch tree**, the values below are
what the node gets at startup, from yaml or from the defaults.

| parameter | code default | shipped launch value | note |
|---|---|---|---|
| `max_gps_accuracy` | **0.1** ([`:535`](src/xbot_positioning.cpp#L535)) | **0.2** ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) | the launch wins; the code default is the stricter one, so any machine whose launch is replaced by an external file silently reverts to 0.1 |
| `min_speed` | 0.1 ([`:534`](src/xbot_positioning.cpp#L534)) | not set | below this the wheel-speed input is not used |
| `debug` | false ([`:536`](src/xbot_positioning.cpp#L536)) | false ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) | gates four debug publishers ([`:569-574`](src/xbot_positioning.cpp#L569)) |
| `publish_2d_odom` | false ([`:537`](src/xbot_positioning.cpp#L537)) | not set | `odom_2d_out` is **not advertised at all** unless set ([`:563-565`](src/xbot_positioning.cpp#L563)) |
| `skip_gyro_calibration` | false ([`:531`](src/xbot_positioning.cpp#L531)) | not set | see below |
| `gyro_offset` | 0.0 ([`:533`](src/xbot_positioning.cpp#L533)) | not set | **only honoured if `skip_gyro_calibration` is also true** ([`:556-559`](src/xbot_positioning.cpp#L556)) — a two-key dependency with no comment saying so |
| `accel_bias_x/y/z` | 0.0 ([`:540-542`](src/xbot_positioning.cpp#L540)) | commented out ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) | any non-zero value sets `skip_accelermoter_calibration = true` ([`:543-547`](src/xbot_positioning.cpp#L543), the misspelling is in the source) |

The external seam is real: [`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)
loads `$(env PARAMS_PATH)/$(env OM_EXT_LOCALIZATION)` when that variable is set, which can replace the whole
block above. Per §4.1, everything in this table is *"as this repo ships it"*; on a robot the answer is
`rosparam get /xbot_positioning/...`.

## Inputs, outputs, services

| direction | topic / service | wiring |
|---|---|---|
| in | `imu_in` | remapped to `/imu/data_raw` ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) — published by `mower_comms`, **not** by the GPS receiver, whose own `~imu` has no subscriber (see [the GPS page](../xbot_driver_gps/README.md)) |
| in | `twist_in` | remapped to `/mower/measured_vel` ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) |
| in | `xb_pose_in` | remapped to `xbot_driver_gps/xb_pose` ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)) |
| in | `/initialpose` | RViz initial-pose tool, absolute topic ([`:579`](src/xbot_positioning.cpp#L579)) → `setPose` |
| out | `odom_3d_out` → **wire `/odom_3d_out`** | `odometry_3d_pub` in [`xbot_positioning.cpp`](src/xbot_positioning.cpp) publishes the bare literal on a node built as `std::make_shared<rclcpp::Node>("xbot_positioning")` — **no namespace**, so no prefix; consumers are `odom_3d_sub` in [`mower_logic.cpp`](../../mower_logic/src/mower_logic/mower_logic.cpp) and `odom_3d_sub` in [`monitoring.cpp`](../../mower_logic/src/monitoring/monitoring.cpp), and both name the **ROS 1** spelling — see the note under the table |
| out | `xb_pose_out` → `xbot_positioning/xb_pose` | [`:567`](src/xbot_positioning.cpp#L567), remapped at [`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py); consumers `mower_logic` ([`:1020`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1020), **queue 0**), `AreaRecordingBehavior` ([`:156,420,429`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L156), including `waitForMessage`), `monitoring`, `heatmap_generator` |
| out | `odom_2d_out`, `kalman_state`, `debug_expected_motion_vector`, `gps_vel`, `gps_baselink` | only when the gates above open ([`:563-574`](src/xbot_positioning.cpp#L563)) |
| service | `xbot_positioning/set_gps_state` | [`:528`](src/xbot_positioning.cpp#L528); client `mower_logic.cpp:999` — this is the live one; the identically-shaped twin in `mower_msgs` (`srv/GPSControlSrv.srv`) has **no server and no client anywhere in this repo**, and [the `mower_msgs` page](../../mower_msgs/README.md#L178) records it as an owner decision, not ours |
| service | `xbot_positioning/set_robot_pose` | [`:529`](src/xbot_positioning.cpp#L529) |

**The odometry name is not the wire name, and this page used to print the wrong one.** In the ROS 1 line this
node advertised `odom_3d_out` on a **private handle**, so the handle — the node's own name — supplied the
`xbot_positioning/` prefix, and nothing in the source ever wrote it. The ROS 2 port copied the literal onto a
node created **without** a namespace, so the wire name is `/odom_3d_out` while both consumers still ask for
`xbot_positioning/odom_3d_out`: one name, an endpoint at each end, nothing joining. The `xb_pose_out` row above
is the same mechanism and **is** repaired — by the launch remap, which is why one output works and the one next
to it does not. A README that printed the ROS 1 spelling for odometry and the repaired spelling for the pose
made that invisible from the documentation side, which is why the table now states wire names. What to do about
it: the re-derivation rule in [the repository agent guide](../../../AGENTS.md); the measured endpoint counts,
and which image they were measured in: `team/epic/epic-1-ros2/artifacts/task-names-census/names-census-2026-12-07.md`.

`KalmanState.msg` ([`msg/KalmanState.msg`](msg/KalmanState.msg)) is explicitly *"intended for debug purposes"* and
is only advertised when `debug` is true — so the filter's internal state (including `sl`/`sa`, the speed and
angular-rate states) is invisible in normal operation.

Two wiring facts worth knowing before debugging: the `uss_slowdown` node's `~odom3d_in` remap is **commented
out** ([`_comms.launch.py`](../../open_mower/launch/include/_comms.launch.py)), and in simulation
`odom_3d_out` is remapped to `/mower/odom` ([`sim_mower_logic.launch.py`](../../open_mower/launch/sim_mower_logic.launch.py)).

## A bug in a debug-only topic

The `gps_baselink` debug message computes its **z** component from the **y** coordinate:

```cpp
gps_baselink.vector.z = msg->pose.pose.position.y - antennaRotated.z();
```
([`:438`](src/xbot_positioning.cpp#L438), compare `:436-437`)

It is only published when `debug` is true, so nothing safety-bearing depends on it — but it is exactly the topic
someone opens to check the antenna offset, and it will be wrong in a way that looks plausible. Fixing it is a
one-character change; this page records it rather than making it.

## ROS 2

- The **two-frame tree** (`map → base_footprint → base_link`, no `odom`) is the port's biggest decision, because
  Nav2 assumes three.
- The **vendored filter** is ours to port; `robot_localization` being packaged for the target distros buys
  nothing here, and the phantom `build_depend` should be removed rather than ported.
- The **gate order** above is behaviour, not configuration: an SPS fix being dropped, the 5-second gap discarding
  a sample, and the 11-sample acquisition rule all survive a port silently unless they are written down.
- The **`max_gps_accuracy` default divergence** (0.1 in code, 0.2 in launch) is the kind of thing that changes
  meaning the moment an external param file replaces the shipped one.
