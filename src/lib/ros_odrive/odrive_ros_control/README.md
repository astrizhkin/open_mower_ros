# odrive_ros_control — the hardware interface that actually runs on the ODrive path

**Tier: contract.** Replaces the upstream 53-line README; its usage claims are reproduced below and its
attribution is kept: this package is part of the vendored **`ros_odrive`** repository — MIT, Copyright (c) 2023
ODrive Robotics ([`../LICENSE`](../LICENSE)). Two upstream statements are load-bearing and worth quoting rather
than paraphrasing: the package *"assumes that the ODrive is already configured and calibrated"*
([`README.md:5`](README.md#L5)) and is marked *"This is a work in progress"*
([`:7`](README.md#L7)).

## What the ROS 2 port changed (task H3), and how to read the sections below

The body of this page is the **survey of the ROS 1 package as it stood at `619748de`**, kept because it
is the map the port was written against. Where it says "as this repo ships it", read it as *before the
port* unless the line is marked otherwise. What is true of this package now:

| ROS 1 (described below) | now, on ros2_control 4.50.0 |
|---|---|
| `base_class_type="hardware_interface::RobotHW"` | `hardware_interface::SystemInterface` ([`odrive_hardware_interface.xml`](odrive_hardware_interface.xml)) |
| `main.cpp` constructs the class and hands it to `ControllerManager cm(&odrive, nh)`; the plugin XML is installed but unused | the class is **loaded by pluginlib from the XML** — the executable builds a `ResourceManager` from a robot description and the manager loads the plugin |
| `AsyncSpinner(2)` + `ros::Rate(50)`, `period` ignored by `read`/`write` | `SingleThreadedExecutor` spun on its own thread + `rclcpp::WallRate`; `read(time, period)`/`write(time, period)` return `hardware_interface::return_type`, and the rate is the manager's (`update_rate`, handed over as a node parameter — `ResourceManagerParams.update_rate` alone does **not** set it) |
| parameters on the node's private handle: `can`, `joints`, `joint_node_ids/<joint>` | the **robot description** is the parameter home: `<param name="can">can0</param>` on the hardware block, `<param name="node_id">2</param>` per joint ([`description/odrive4x4.urdf`](description/odrive4x4.urdf)). No path folds ControllerManager node parameters into hardware parameters (measured), so there is nothing left on a node handle to fold |
| `init()` registers 3 command + 1 state interface per axis unconditionally | the **description declares** them; this port declares `velocity` in and out on all four joints (the joints and ids come from [`odrive4x4.yaml`](../../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml)). Values move through `set_state`/`get_state`/`set_command`/`get_command` keyed `"<joint>/<interface>"`; `export_state_interfaces()`/`export_command_interfaces()` still exist in 4.50.0 but are `[[deprecated]]` and are not used |
| `doSwitch` over `ControllerInfo`, matched against ROS 1 C++ type-name strings | `prepare_command_mode_switch()` / `perform_command_mode_switch()` over the interface-name vectors; the enable flags are set from the interface names the manager hands over |
| `~sdo` service on the plugin's private handle | `/<component-name>/sdo` — the prefix is re-derived from the component node's own name, because a bare relative name in rcl resolves against the node's **namespace**, not its name (measured: the first port published `/odrive_status` with the node listed as `/odrive_driver`) |
| failure mode: missing params → `init()` false → exit 1 → respawn loop | unchanged in shape, now two-stage: a missing `<param>` in the description aborts `on_init` (the parser reports it), and a CAN interface that cannot be opened returns `CallbackReturn::FAILURE` from `on_configure` and the host exits 1 for `respawn=True` (brief §3.1 D5) |

Two behaviours carried over **unchanged**, deliberately, because they are the ROS 1 semantics the
surviving consumer (`mower_comms::ODriveDrive`, inert today) reads: the completeness masks that gate
the two status publishers (`ODriveStatus` `0b111`, `ControllerStatus` `0b0111`) and the init ladder with
its retry budget. Both are exercised on a real CAN link by
[`test/vcan_tier3_test.cpp`](test/vcan_tier3_test.cpp).

## This is the ODrive stack the shipped launch starts

[`_odrive_can4x4.launch.py:30-35`](../../../open_mower/launch/ros2/include/_odrive_can4x4.launch.py#L30) starts
`odrive_ros_control_node` under the node name **`odrive_driver`**, and
[`_odrive_can4x4.launch:18-21`](../../../open_mower/launch/include/_odrive_can4x4.launch#L18) spawns
`/front/joint_publisher /front/velocity_controller /rear/joint_publisher /rear/velocity_controller`. The sibling
package's own node is commented out in the same file
([`:8-9`](../../../open_mower/launch/include/_odrive_can4x4.launch#L8)). **The CAN wire protocol — identifier
packing, command ids, endianness — is owned by
[the `odrive_can` page](../odrive_node/README.md) and is not restated here.** This page owns the ros_control seam.

## The plugin manifest is real, and the shipped node does not use it

- `package.xml:24-26` exports a pluginlib description file:
  `<hardware_interface plugin="${prefix}/odrive_hardware_interface.xml"/>`.
- [`odrive_hardware_interface.xml:1-4`](odrive_hardware_interface.xml#L1) declares
  `path="odrive_ros_control_plugin"`, class `odrive_ros_control_plugin/ODriveHardwareInterface`, and
  **`base_class_type="hardware_interface::RobotHW"`** — the ROS 1 hardware-interface ABI, spelled out.
- **But [`src/main.cpp:12-19`](src/main.cpp#L12) constructs the class directly** and hands it to
  `controller_manager::ControllerManager cm(&odrive, nh)`. Nothing calls `pluginlib::ClassLoader`.

So as this repo ships it the plugin route exists and is not taken: the class is **statically linked into its own
executable**, and the XML plus the `<export>` block are installed anyway
([`CMakeLists.txt:79-84`](CMakeLists.txt#L79)). That matters for the port, because the two ROS 2 routes
(`hardware_interface::SystemInterface` loaded by `controller_manager`, or a hand-rolled node) are chosen
differently depending on which of these the code actually uses — and today it uses neither.

## The control loop

[`src/main.cpp:21-37`](src/main.cpp#L21): `AsyncSpinner(2)`, a **50 Hz** `ros::Rate`, and the classic ROS 1
ros_control order — `odrive.read(now, period)` → `cm.update(now, period)` → `odrive.write(now, period)`. The
`period` argument is passed to `read`/`write` and **ignored by both**
([`odrive_hardware_interface.cpp:113,234`](src/odrive_hardware_interface.cpp#L113) — the parameter is commented
out in the definition).

## Parameters — and the failure mode when they are missing

All read from the **private** handle, i.e. `odrive_driver/…` as launched:

| parameter | required? | default | where |
|---|---|---|---|
| `can` | no | `can0` ([`:35`](src/odrive_hardware_interface.cpp#L35)) | SocketCAN interface |
| `joints` | **yes** ([`:38-41`](src/odrive_hardware_interface.cpp#L38)) | — | list of joint names, one axis each |
| `joint_node_ids/<joint_name>` | **yes, per joint** ([`:46-49`](src/odrive_hardware_interface.cpp#L46)) | — | CAN node id for that axis |

Shipped values: [`odrive4x4.yaml:1-12`](../../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml#L1)
sets `can: can0`, four joints, and the CAN ids `front_left 2, front_right 3, rear_left 0, rear_right 1`;
[`:14-22`](../../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml#L14) sets
`left_wheel_radius_multiplier: -1.0` / `right_wheel_radius_multiplier: 1.0` for both axles. The same launch also
loads `$(env OM_BODY)/drive4x4.yaml` first
([`_odrive_can4x4.launch:2-3`](../../../open_mower/launch/include/_odrive_can4x4.launch#L2)), and
[`OM_EXT_DRIVE_PARAMS` + `PARAMS_PATH`](../../../open_mower/launch/include/_odrive_can4x4.launch#L6) can override
the whole block. There is **no `.cfg`** in this package, so none of this is in the 134-parameter census — the
census is a floor — and **no `dynamic_reconfigure` spawner exists anywhere in the launch tree**.

**Failure mode:** a missing `joints` or `joint_node_ids/...` makes `init()` return false, `main` logs
`ROS_FATAL` and returns 1 ([`main.cpp:14-17`](src/main.cpp#L14)) — and the launch starts the node with
**`respawn="true"`** ([`_odrive_can4x4.launch:13`](../../../open_mower/launch/include/_odrive_can4x4.launch#L13)),
so a parameter typo produces an **infinite respawn loop**, not a clean stop. A CAN interface that is down fails the
same way ([`odrive_hardware_interface.cpp:97-101`](src/odrive_hardware_interface.cpp#L97)) — which is the opposite
of `odrive_can`, which retries forever in-process.

## Which interfaces are registered, and what happens when nothing claims one

`init()` registers a state handle and **three** command interfaces per axis — position, velocity, effort — each
pointing at its own setpoint member
([`:54-87`](src/odrive_hardware_interface.cpp#L54)). The drive's control mode is then chosen by **which interface a
controller has claimed**, with precedence position → velocity → torque
([`:456-470`](src/odrive_hardware_interface.cpp#L456), and the same precedence when writing
[``:308-323`](src/odrive_hardware_interface.cpp#L308)).

Two consequences that are easy to miss:

- **If no command interface is claimed, the axis is put to `AXIS_STATE_IDLE`**
  ([`:465-469`](src/odrive_hardware_interface.cpp#L465)) — and the same happens when the interface is inactive
  ([`:440-445`](src/odrive_hardware_interface.cpp#L440)). Unloading or killing a controller therefore **parks the
  drive**, which is the safe direction but is not documented upstream.
- `INPUT_MODE_PASSTHROUGH` is always set ([`:453`](src/odrive_hardware_interface.cpp#L453)), and errors are cleared
  on every mode set ([`:473`](src/odrive_hardware_interface.cpp#L473)).

## `doSwitch` is the ROS 1 claim/release ABI, matched by hard-coded strings

[`doSwitch`](src/odrive_hardware_interface.cpp#L347) receives `start_list` / `stop_list` of
`hardware_interface::ControllerInfo` and enables the corresponding input by comparing
`resource.hardware_interface` against the **string literals**
`"hardware_interface::PositionJointInterface"`, `…VelocityJointInterface…`, `…EffortJointInterface…`
([`:361-368`](src/odrive_hardware_interface.cpp#L361),
[`:380-387`](src/odrive_hardware_interface.cpp#L380)), then calls `set_axis_command_mode` if anything changed
([`:393-395`](src/odrive_hardware_interface.cpp#L393)).

**This is the migration surface, stated concretely.** In `ros2_control` there is no `doSwitch` over
`ControllerInfo`: claiming is declared in `HardwareInterface::export_state_interfaces()` /
`export_command_interfaces()` using short names (`"velocity"`), lifecycle is
`on_configure/on_activate/on_deactivate` returning `CallbackReturn`, and `read`/`write` return
`hardware_interface::return_type`. The string literals above are the part that has no counterpart — they are ROS 1
C++ type names used as a runtime protocol.

## CAN dropout: what the interface actually does

The task asks whether the interface reports failure, holds the last command, or goes silent. From the code:

- **Connection is heartbeat-based**: an axis is connected if a heartbeat arrived within
  `HEARTBEAT_TIMEOUT_SEC = 0.5` ([`:139`](src/odrive_hardware_interface.cpp#L139), constant
  [`:17`](src/odrive_hardware_interface.cpp#L17)); transitions are logged once, then throttled
  ([`:143-155`](src/odrive_hardware_interface.cpp#L143)).
- **`write()` skips a disconnected axis entirely**
  ([`:245-247`](src/odrive_hardware_interface.cpp#L245)) — **no zero command is sent**. What the motor then does is
  decided by the drive's own watchdog configuration, which is **not in this repository** and is not verified here.
- **The watchdog error is deliberately tolerated**: `query_errors` skips when the only error is
  `AXIS_ERROR_WATCHDOG_TIMER_EXPIRED` ([`:297`](src/odrive_hardware_interface.cpp#L297)).
- **One axis's send failure stalls all four for 200 ms.** `write()` checks a *global* CAN send cooldown
  (`SEND_FAIL_COOLDOWN = 0.2`, [`:21`](src/odrive_hardware_interface.cpp#L21)) and while it is active it skips
  setpoints for every axis, counting the dropped frames and logging the total when it clears
  ([`:236-240, 260-263`](src/odrive_hardware_interface.cpp#L236)).
- **Init gives up and never retries.** The state machine waits `INIT_DELAY_SEC = 2.0`, confirms within
  `INIT_CONFIRM_SEC = 0.5`, retries `INIT_RETRY_LIMIT = 5` times
  ([`:270-293`](src/odrive_hardware_interface.cpp#L270), constants
  [`:16-20`](src/odrive_hardware_interface.cpp#L16)); after the fifth failure it sets `connected = false` and
  `init_state_ = INIT_IDLE` ([`:283-286`](src/odrive_hardware_interface.cpp#L283)). Because `read()` recomputes
  `connected` from heartbeats, an axis that later starts answering is marked connected again **without the init
  sequence ever re-running** — setpoints resume on the assumption the drive is already in closed-loop control.
- **Status publishing is timeout-tolerant, and the warnings are commented out.** `odrive_status` and
  `controller_status` are published when the group is complete **or** when
  `STATUS_TIMEOUT_SEC = 1.0` has passed, carrying the last values with their original stamps
  ([`:164-181`](src/odrive_hardware_interface.cpp#L164),
  [`:195-221`](src/odrive_hardware_interface.cpp#L195)); the two `ROS_WARN` lines that would have reported the
  stale fields are commented out ([`:181-183`](src/odrive_hardware_interface.cpp#L181),
  [`:220-222`](src/odrive_hardware_interface.cpp#L220)). This is the **mirror image** of `odrive_can`'s
  all-or-nothing gate: there, a missing cyclic message means the topic never publishes; here, a missing field means
  **stale values keep publishing silently**.

## Units — the `rpm` question, and a correction to the sibling page

This package converts in both directions, consistently:

- read: `vel_estimate_ = msg.Vel_Estimate * (2 * M_PI)`
  ([`:573`](src/odrive_hardware_interface.cpp#L573)) — the drive's turns/s become **rad/s**;
- write: `msg.Input_Vel = axis.vel_setpoint_ / (2 * M_PI)` and
  `msg.Input_Pos = axis.pos_setpoint_ / (2 * M_PI)`
  ([`:310,316`](src/odrive_hardware_interface.cpp#L310)) — joint rad and rad/s become turns.

So the ros_control side of this seam is **rad and rad/s**, and the assumption "the drive reports turns" is made
exactly once, at [`:573`](src/odrive_hardware_interface.cpp#L573).

**That closes a gap I left open on the sibling page.** [The `odrive_can` page](../odrive_node/README.md) records
`mower_comms`'s `status.rpm = vel_estimate_rads * 60 / (2*M_PI)`
([`ODriveDrive.hpp:52`](../../../mower_comms/src/ODriveDrive.hpp#L52)) and flags the rad/s assumption as
unverified. **The producer of that field is this line**, and it multiplies by 2π — so the two ends are consistent
with each other, and the only remaining external question is whether ODrive's CAN `Vel_Estimate` really is
turns/s. The caution was right to be cautious; this page supplies the missing half, and the sibling page's wording
can be tightened to point here.

## The command path is open as this repo ships it

The two velocity controllers get their input on **`/cmd_vel_safe`**:
[`_odrive_can4x4.launch:14-15`](../../../open_mower/launch/include/_odrive_can4x4.launch#L14) remaps
`/front/velocity_controller/cmd_vel` and `/rear/velocity_controller/cmd_vel` to it — **the same remap appears in
`_hoverboard4x4.launch:8,14`**. **No node in this repository publishes `/cmd_vel_safe`.** `twist_mux` is launched
with `cmd_vel_out` remapped to **`/cmd_vel`**
([`open_mower.launch:85-88`](../../../open_mower/launch/open_mower.launch#L85), the entries under `topics:` in [`twist_mux_topics.yaml`](../../../open_mower/params/twist_mux_topics.yaml)), and
`/cmd_vel` is consumed by `mower_comms` ([`mower_comms.cpp:1237`](../../../mower_comms/src/mower_comms.cpp#L1237)).
**What arrives on that path is a plain `geometry_msgs/msg/Twist`, and that is not a fact about this package
or about `twist_mux`'s code**: it is set by `use_stamped` in the mux file together with
`controller_server.ros__parameters.enable_stamped_cmd_vel` in
[`nav2_controller_server.yaml`](../../../open_mower/params/nav2_controller_server.yaml), which this tree does
not set. The coupling — and the input that goes silent, without an error, when one side changes and the other
does not — is written on [the parameter-surface page](../../../open_mower/params/README.md).

And `mower_comms` **does not command the wheels through its ODrive integration at all**: every use of
`wheel_drive` is status or feedback — `getESCStatus`
([`:463-466`](../../../mower_comms/src/mower_comms.cpp#L463)), `getAxleStatusAge`
([`:469-470`](../../../mower_comms/src/mower_comms.cpp#L469)), `getWheelPosition`
([`:500-503`](../../../mower_comms/src/mower_comms.cpp#L500)), `resetVelocityIntegrators`
([`:279`](../../../mower_comms/src/mower_comms.cpp#L279)), `init`
([`:1250`](../../../mower_comms/src/mower_comms.cpp#L1250)). There is no velocity setter call.

**So, as this repo ships it:** the ODrive path's *status* is complete (`odrive_driver` → `mower_comms::ODriveDrive`
→ `ESCStatus` and wheel positions for odometry), and its *command* side ends at a topic nothing in the repository
writes. A ROS subscriber that never receives a message does not reset its command, so **the last setpoint written
to the controllers persists**; nothing here writes zero. Whether a given machine has something outside this repo
publishing `/cmd_vel_safe` is a running-machine question — `rostopic info /cmd_vel_safe` — not a repository one.

## The `sdo` service is a raw firmware escape hatch

[`srv/SDO.srv`](srv/SDO.srv#L1) exposes a CAN SDO read/write directly: `axis_name`, `opcode` (0=READ, 1=WRITE),
`endpoint_id`, a **raw 4-byte `value`** that the comment says is bitcast to float32 or uint32 depending on the
endpoint, `timeout_sec` (defaulting to 0.5 s in code,
[`odrive_hardware_interface.cpp:499`](src/odrive_hardware_interface.cpp#L499)), and `async` for fire-and-forget.
`mower_comms::ODriveDrive` calls it as `odrive_driver/sdo`
([`ODriveDrive.hpp:23`](../../../mower_comms/src/ODriveDrive.hpp#L23)). **Any caller on the machine can write an
arbitrary firmware word to any axis at runtime; nothing in this repository restricts who calls it.** Recorded as a
capability with a consequence, not as a defect to fix.

## Build notes

- Two targets — `odrive_ros_control_plugin` (SHARED) and `odrive_ros_control_node` — and **each compiles
  `../odrive_base/src/epoll_event_loop.cpp` and `socket_can.cpp` into itself**
  ([`CMakeLists.txt:43-51`](CMakeLists.txt#L43)). With `odrive_can` doing the same, the same two files are compiled
  **three times** in this repository; `odrive_base` is not a package, so catkin has no dependency edge to order
  them. (The outside-the-package include export is described on the sibling page.)
- `install(DIRECTORY include/${PROJECT_NAME}/ …)`
  ([`CMakeLists.txt:94`](CMakeLists.txt#L94)) names `include/odrive_ros_control/`, which **does not exist** — the
  only header is `include/odrive_hardware_interface.hpp`. Flagged as a hazard; **not verified by building**.
- No C++ standard is declared anywhere in `src/lib/ros_odrive`; see the sibling page for why that matters.

## ROS 2

- **Rewrite, not rename:** `doSwitch` + `ControllerInfo` + the three string literals; `RobotHW` base class; the
  `read`/`write` signatures; the pluginlib `<export>` in `package.xml` (removed in ROS 2 in favour of
  `pluginlib_export_plugin_description_file(hardware_interface …)`).
- **Carries over cleanly:** the SocketCAN/epoll layer in `odrive_base`, the ODrive command structs, the unit
  conversions at [`:310,316,573`](src/odrive_hardware_interface.cpp#L310), and the timeout constants — though all
  six are hard-coded ([`:16-21`](src/odrive_hardware_interface.cpp#L16)) and should become parameters in a port,
  because today they are invisible to every tool that reads parameters.
- **Decide deliberately:** whether the port keeps the "publish stale status after a timeout" behaviour
  ([`:164-221`](src/odrive_hardware_interface.cpp#L164)) or the sibling's "never publish" gate. They are opposite
  choices about the same failure, and a consumer that assumes one breaks on the other.
