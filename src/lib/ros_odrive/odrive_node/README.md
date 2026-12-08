# odrive_can — the ODrive CAN node, and why this repo uses its messages but not its node

**Tier: contract.** Replaces the upstream 79-line README, whose interface documentation is reproduced below
because it is accurate about the protocol. Attribution first: this package is part of the **vendored upstream
`ros_odrive` repository** — MIT, Copyright (c) 2023 ODrive Robotics ([`../LICENSE`](../LICENSE)), described by its
own README as *"ROS Package for ODrive (3.6 compatible)"* requiring *"ROS >= Noetic"*
([`../README.md:1,21`](../README.md#L1)).

## What task H3 changed on this page

This page is the survey of the **ROS 1 package as it stood at `619748de`**, kept as the map the port was
written against; the sections below describe that state unless marked otherwise. What is true now:

* the package **builds**: its manifest is format 3 (`ament_cmake`, name **`odrive_can`**, directory still
  `odrive_node`), its `COLCON_IGNORE` is deleted, and `tools/PACKAGE_STATE.txt:27` records it as
  `ros2-code`. It was never inert, but it was excluded; now it is in the kept set the ignore generator
  prints;
* the node is a real `rclcpp::Node` subclass named **`ODriveCanNode`** — the ROS 2 original's name, which
  the ROS 1 back-port had renamed. On the wire it publishes `/odrive_can_node/…` only if launched with
  that namespace; standalone it keeps the node-name prefix, and the message/service types are generated
  by rosidl (`ControlMessage`, `ControllerStatus`, `ODriveStatus`, `AxisState`);
* it still is **not launched**: the ROS 2 tree's
  [`_odrive_can4x4.launch.py`](../../../open_mower/launch/ros2/include/_odrive_can4x4.launch.py) starts
  `odrive_ros_control`'s host, not this executable. So the "two alternatives" question the page raises is
  still open — H3 made both of them buildable, and chose neither;
* the CAN half is unchanged in behaviour except where the brief required it: the send-failure cooldown and
  the explicit `is_initialized()` now live in `odrive_base`, and the event loop can be stopped so the
  process exits by joining its own thread instead of detaching it.

## Name, and the sentence that explains the whole layering

- **The directory is `odrive_node/`; the catkin package is `odrive_can`** ([`package.xml:3`](package.xml#L3),
  [`CMakeLists.txt:2`](CMakeLists.txt#L2)). Every reference elsewhere in this repo uses `odrive_can`, which is why
  searching for "odrive_node" finds a directory and nothing else.
- The upstream README states the layering in one line: **"`odrive_node` and `odrive_ros_control` are two alternative
  approaches and cannot be used at the same time"** ([`../README.md:10`](../README.md#L10)).
- **The README's own title is wrong about the ROS generation**: *"Standalone ODrive ROS2 node"*
  (the upstream text this page replaces, repeated at its `:35,46`) in a package that is
  catkin + `message_generation` + `roscpp` ([`CMakeLists.txt:9-14`](CMakeLists.txt#L9)) on a parent that says
  Noetic. Everything below says **ROS 1**.

## As this repo ships it, this node is not launched — but the package is still load-bearing

[`_odrive_can4x4.launch:8-9`](../../../open_mower/launch/include/_odrive_can4x4.launch#L8) contains the node for
this package **commented out**. What actually starts is the *other* alternative:
`odrive_ros_control`'s `odrive_ros_control_node`, launched under the node name **`odrive_driver`**
([`:12-16`](../../../open_mower/launch/include/_odrive_can4x4.launch#L12)) plus a `controller_spawner` for
`/front` and `/rear` velocity controllers
([`:18-21`](../../../open_mower/launch/include/_odrive_can4x4.launch#L18)).

**Deleting this package would still break the build**, because `mower_comms` includes its generated headers
([`mower_comms.cpp:27-28`](../../../mower_comms/src/mower_comms.cpp#L27)) and lists it as a catkin component
([`mower_comms/CMakeLists.txt:20`](../../../mower_comms/CMakeLists.txt#L20)). So the honest statement is:

> **As this repo ships it, `odrive_can` is used for its three messages and one service, and not for its node.**
> The live ODrive status path is `odrive_driver` (from `odrive_ros_control`) → `mower_comms::ODriveDrive`, which
> subscribes to `/odrive_driver/controller_status` and `/odrive_driver/odrive_status` and calls
> `odrive_driver/sdo` ([`ODriveDrive.hpp:16-23`](../../../mower_comms/src/ODriveDrive.hpp#L16)).

Which ESC stack a given machine runs is **not answerable from this repository**:
[`_comms.launch:46`](../../../open_mower/launch/include/_comms.launch#L46) includes
`launch/include/_$(env OM_DRIVE_ESC_TYPE).launch` — **`$(env)` with no default** — and both `hoverboard4x4.yaml`
and `odrive4x4.yaml` are present under `params/hardware_specific/STRIGA/`. Settling it means
`echo $OM_DRIVE_ESC_TYPE` on the robot.

## The wire contract

CAN identifiers pack the node id and the command id: send is `node_id_ << 5 | CmdId6::k…`
([`src/odrive_can_node.cpp:42`](src/odrive_can_node.cpp#L42)); receive masks them back out as
`(can_id >> 5) & 0x3F` for the node and `can_id & 0x1F` for the command
([`:89,91`](src/odrive_can_node.cpp#L89)) — a **6-bit node id (0–63)** and a **5-bit command id (0–31)**.
The command table the node implements is the commented enum at
([`:8-22`](src/odrive_can_node.cpp#L8)): heartbeat `0x001`, error `0x003`, set-axis-state `0x007`, encoder
estimates `0x009`, controller mode / input pos / input vel / input torque `0x00b–0x00e`, iq `0x014`, temperature
`0x015`, bus voltage `0x017`, clear errors `0x018`, torques `0x01c`.

Every payload field is read and written **little-endian** through
[`include/byte_swap.hpp`](include/byte_swap.hpp#L79) (`read_le<T>` / `write_le<T>`), which
`static_assert`s `std::has_unique_object_representations_v<T>` ([`:15`](include/byte_swap.hpp#L15)) and branches on
`std::endian` ([`:25`](include/byte_swap.hpp#L25)) — both **C++20**, which matters below. Each frame's length is
checked before parsing (`verify_length`, e.g. [`:93`](src/odrive_can_node.cpp#L93)), and commands seen on the bus
from **another** master are ignored rather than mirrored
([`:151-158`](src/odrive_can_node.cpp#L151)) — so two hosts can share the bus without double-driving, which is the
mechanism behind the "cannot be used at the same time" warning.

### The publish gate is all-or-nothing, and that is a silent failure mode

A status message is emitted only when **every** member of its group has been seen since the last publish:

```cpp
if (ctrl_pub_flag_ == 0b1111) { ctrl_publisher_.publish(ctrl_stat_); ctrl_pub_flag_ = 0; }
if (odrv_pub_flag_ == 0b111)  { odrv_publisher_.publish(odrv_stat_); odrv_pub_flag_ = 0; }
```
([`:165-173`](src/odrive_can_node.cpp#L165))

The upstream README documents the prerequisite: the ODrive itself must have the cyclic messages enabled —
`error_msg_rate_ms`, `temperature_msg_rate_ms`, `bus_voltage_msg_rate_ms` for `odrive_status`;
`heartbeat_msg_rate_ms`, `encoder_msg_rate_ms`, `iq_msg_rate_ms`, `torques_msg_rate_ms` for `controller_status`
(`README:29-46`). **The consequence this page adds:** if even one of those rates is left at zero in the drive's
config, the corresponding ROS topic **never publishes at all** — there is no partial message and no warning — and
`mower_comms::ODriveDrive` then reports the wheel as having no status
([`ODriveDrive.hpp:184,193`](../../../mower_comms/src/ODriveDrive.hpp#L184)). A misconfigured drive looks like a
disconnected wheel.

## Parameters

No `.cfg` file exists in this package, so all three are plain reads and **none of them appears in the
134-parameter census** — the census is a floor. And since **no `dynamic_reconfigure` spawner exists anywhere in the
launch tree**, they are fixed at startup.

| parameter | default | where | note |
|---|---|---|---|
| `interface` | `can0` ([`:55`](src/odrive_can_node.cpp#L55)) | `init()` | the SocketCAN interface name |
| `node_id` | 0 ([`:56`](src/odrive_can_node.cpp#L56)) | `init()` | see the defect below |
| `axis_idle_on_shutdown` | false ([`:57`](src/odrive_can_node.cpp#L57)) | `init()` | when true, `deinit()` sends `AXIS_STATE_IDLE` ([`:39-46`](src/odrive_can_node.cpp#L39)) |

CAN bring-up **retries forever**: if the interface is down the node logs a warning and tries again every 3 s until
ROS shuts down ([`:59-68`](src/odrive_can_node.cpp#L59)) — the comment says *"1 Hz retry"* while the rate is
`3.0`, so the comment is the thing that's wrong. A node started before `ip link set can0 up` is not failed; it is
waiting, which is worth knowing when bring-up looks hung.

**Defect, recorded not fixed:** `node_id` is read through a type pun —
`nh_.param<int>("node_id", reinterpret_cast<int&>(node_id_), 0)` ([`:56`](src/odrive_can_node.cpp#L56)) — while the
member is declared `uint16_t` ([`include/odrive_can_node.hpp:55`](include/odrive_can_node.hpp#L55)). A 4-byte `int`
is written into a 2-byte member: an out-of-bounds write of two bytes past the field, on top of the aliasing. It
happens to work on the compilers and layouts in use; it is still the kind of thing that must not be carried into a
port as "known good".

## Topic names are not what the README says

`main` constructs the node handle with the **literal string** `"ODriveCanNode"`
([`src/main.cpp:9`](src/main.cpp#L9)), so the topics and services this node advertises are
`<ns>/ODriveCanNode/control_message`, `…/controller_status`, `…/odrive_status`, `…/request_axis_state`,
`…/clear_errors` — **not** the bare `/control_message` etc. that the README documents. The upstream example launch
sets `namespace: odrive_axis0` ([`launch/example_launch.yaml:7`](launch/example_launch.yaml#L7)), which would make
them `/odrive_axis0/ODriveCanNode/…`. With four ODrives — `odrive4x4.yaml` assigns CAN node ids
`front_left 2, front_right 3, rear_left 0, rear_right 1`
([`odrive4x4.yaml:8-12`](../../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml#L8)) — one node per axis
is required, so the namespace is not cosmetic: without it the four nodes publish the same names.

`launch/example_launch.yaml` is **upstream example material, not the shipped wiring** — and its install rule is
commented out ([`CMakeLists.txt:73-75`](CMakeLists.txt#L73)), so it is not reachable through
`$(find odrive_can)/launch/` in an installed workspace.

## The one service blocks for at least a second

`request_axis_state` waits on a condition variable with a **minimum 1 s** hold-off, and additionally waits for the
procedure to leave `BUSY` unless CLOSED_LOOP was requested
([`:195-200`](src/odrive_can_node.cpp#L195)). The README states the requirement for heartbeat messages
(`README:52`). Because `condition_variable::wait` releases its lock while blocked, the CAN receive path keeps
running during the wait — checked, and stated here so nobody "fixes" a stall that isn't there. What *is* true is
that the call occupies a ROS callback slot for ≥1 s, so a state change serialises behind it.

## `rpm` on this path — the fourth drive path in `task-61`

`mower_comms` fills the ESC status for the ODrive path as:

```cpp
status.rpm = vel_estimate_rads * 60 / (2 * M_PI);
```
([`ODriveDrive.hpp:52`](../../../mower_comms/src/ODriveDrive.hpp#L52))

i.e. **it treats `ControllerStatus.vel_estimate` as rad/s** — the variable name asserts the unit rather than
deriving it. **Narrowed by the follow-up pass on this package:** the producer of that field is
`odrive_ros_control`'s hardware interface, and it multiplies the raw CAN value by 2π on the way in
([`odrive_hardware_interface.cpp:573`](../odrive_ros_control/src/odrive_hardware_interface.cpp#L573)), so the two
ends of this repository's chain are **consistent with each other**. What remains open is upstream's convention —
whether ODrive's CAN `EncoderEstimates` velocity is rad/s or rev/s — which is a question about the drive's
protocol documentation, not about this repository; **if it is rev/s, the reported rpm is overstated by 2π.**
Marked unverified deliberately, and it is the same family as the other drive paths: the xesc path copies a value
straight through (`mower_comms.cpp:329`), the hoverboard path synthesises one, and
[the `mower_msgs` page](../../../mower_msgs/README.md) owns the statement that `rpm` has no consistent meaning
across them.

## The drive-backend selection defect — pointer only

This is the switch that decides whether an ODrive machine gets the ODrive backend at all, so it belongs on this
page as a pointer — but **the defect is owned by
[the `mower_comms` page, which records it as finding 5](../../../mower_comms/README.md#L267)**, including the
code, the consequence, and the reason it is latent today. Read it there.

The only thing this page adds is the local consequence: **as this repo ships it, the ODrive backend is the only
one that can start**, so everything above about `odrive_can` being load-bearing for messages only, and about
`odrive_ros_control` being the live node, describes the single reachable configuration.

## `odrive_base` is not a package, and the build reaches outside the package directory

`src/lib/ros_odrive/odrive_base/` has **no `package.xml` and no `CMakeLists.txt`** — it is a shared header/source
collection. This package consumes it by **relative path**: `catkin_package(INCLUDE_DIRS include ../odrive_base/include)`
and `include_directories(… ../odrive_base/include)`
([`CMakeLists.txt:36,40-44`](CMakeLists.txt#L36)), and it **compiles the base's sources into its own executable**
([`:47-53`](CMakeLists.txt#L47)). Consequences:

- the same `socket_can.cpp` / `epoll_event_loop.cpp` are compiled separately by each consumer, so there is no
  single object and no shared state between them;
- `odrive_base` is invisible to catkin's dependency graph — editing it does not create a rebuild ordering between
  the two consumers;
- exporting `../odrive_base/include` through `catkin_package` publishes a path **outside the package**, which is
  fragile the moment the package is installed or moved.

**Build hazard:** no C++ standard is declared anywhere in `src/lib/ros_odrive`, and the one attempt is commented
out — `#target_compile_features(odrive_can_node PRIVATE cxx_std_17)`
([`CMakeLists.txt:55`](CMakeLists.txt#L55)) — while `byte_swap.hpp` uses C++20 facilities
(`std::endian`, `std::has_unique_object_representations_v`). Whether this compiles therefore depends on the
compiler's default standard on the build machine. **Not verified by building** — this is a statement about the
files, and settling it means running `catkin build` on the target toolchain.

## The ROS 2 example that is not a package

`src/lib/ros_odrive/odrive_botwheel_explorer/` contains a **ROS 2** launch file
(`launch/botwheel_explorer.launch.py`) and `ros2_control` xacro files
(`description/urdf/diffbot.ros2_control.xacro`), but **no `package.xml` and no `CMakeLists.txt`** — so neither
catkin nor colcon will see it. It is upstream example material for the BotWheel Explorer. It is worth knowing it
exists: it is the only ROS 2 code in this vendored repo, and it is not built.

## ROS 2

- **Reusable:** the CAN layer is plain Linux (`socket_can.cpp`, `epoll_event_loop.cpp`) with no ROS dependency in
  its logic, and the message/service definitions port mechanically. The protocol constants are the contract and do
  not change.
- **Rewrite:** the catkin build (`message_generation`, `catkin_package`, `add_message_files`) and the `roscpp`
  node handle model.
- **Decide first:** this package and `odrive_ros_control` are alternatives
  ([`../README.md:10`](../README.md#L10)); the port should pick one rather than carrying both, and as this repo
  ships it the one that runs is `odrive_ros_control` — whose own page is
  [`../odrive_ros_control/README.md`](../odrive_ros_control/README.md) (upstream text, 53 lines; a wave-2 task
  covers it).
- **Fix while porting, not after:** the `node_id` type pun, the undeclared C++ standard, and the
  outside-the-package `odrive_base` include path.
