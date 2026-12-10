# hoverboard_driver — a hoverboard as a `ros_control` robot

**TIER: substantial.** This is one of the two drive stacks the product ships. It is already `ros_control`, so
the ROS 2 move is the same shape as today — but it is a fork we carry, it is tied to a specific modified
firmware, and the odometry the localiser actually uses does **not** come from the `diff_drive_controller`
sitting on top of it.

Note the two spellings: the **directory** is `hoverboard-driver`, the **ROS package** is `hoverboard_driver`.
Cite each by its own.

**What this package builds on the ROS 2 branch (H5, h5-brief §0.4): the two `msg/` interfaces only.**
The `COLCON_IGNORE` marker is gone and the package is `ament_cmake`, but it is a **msgs-only
carve-out**: `HoverboardState.msg` / `HoverboardStateStamped.msg` build under the unchanged package
name (the wire type token is record contract), while the **driver executable stays deferred, at the
target, with the reason** (CMakeLists comment quoting ladder §7: it breaks only hoverboard4x4 bodies,
and the STRIGA selection is `odrive_can4x4`). Every other sentence on this page describes the ROS 1
line — on `ros2_dev` no `hoverboard_driver` node can start, so its topic/parameter surface is inert
(`tools/PACKAGE_STATE.txt` says which state it is actually in).

**Msg field names moved to snake_case at the H5 port.** The Jazzy rosidl adapter refuses
camelCase fields (`'cmdR' is an invalid field name`, measured — see acceptance/H5/raw/11 at
the epic), and h5-brief §0.4 pre-authorized this branch: rename with a review flag. Types,
units, order and the UPPER constants are untouched; the wire type token is unchanged. The
driver that fills these fields is the deferred part of the carve-out, so no product consumer
sees the old spellings on this branch — when the driver is ported, its access sites follow the
twelve renamed fields (named in msg/HoverboardState.msg's comment); `mower_comms`'s
`HoverboardDrive.hpp` view already does.

## Where it runs

`_comms.launch:46` includes `_$(env OM_DRIVE_ESC_TYPE).launch`, so `OM_DRIVE_ESC_TYPE=hoverboard4x4` selects
[`_hoverboard4x4.launch`](../../open_mower/launch/include/_hoverboard4x4.launch). That file starts **two**
`hoverboard_driver` nodes — one in namespace `front`, one in `rear` — each with its own
`controller_manager` spawner loading `joint_publisher` and `velocity_controller`
([`_hoverboard4x4.launch:7-18`](../../open_mower/launch/include/_hoverboard4x4.launch#L7)). Two hoverboards,
four wheels. Both axles take commands from the same place:
`/front|rear/velocity_controller/cmd_vel` remapped to
**`/cmd_vel_safe`** ([`:8`](../../open_mower/launch/include/_hoverboard4x4.launch#L8),
[`:14`](../../open_mower/launch/include/_hoverboard4x4.launch#L14)).

The same body can run either stack: STRIGA ships
[`hoverboard4x4.yaml`](../../open_mower/params/hardware_specific/STRIGA/hoverboard4x4.yaml) **and**
[`odrive4x4.yaml`](../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml), plus a shared
[`drive4x4.yaml`](../../open_mower/params/hardware_specific/STRIGA/drive4x4.yaml). The sign conventions differ
between them: the hoverboard config uses `direction: 1` per board with radius multipliers `1.0`
([`hoverboard4x4.yaml:4,14-15`](../../open_mower/params/hardware_specific/STRIGA/hoverboard4x4.yaml#L4)),
the ODrive config uses `left_wheel_radius_multiplier: -1.0`
([`odrive4x4.yaml:16-17`](../../open_mower/params/hardware_specific/STRIGA/odrive4x4.yaml#L16)). Do not copy a
working config from one stack to the other.

## Upstream, and what carrying a fork costs here

- Upstream is [`alex-makarov/hoverboard-driver`](https://github.com/alex-makarov/hoverboard-driver). The
  [`LICENSE`](LICENSE) in this tree is **MIT, Copyright (c) 2021 Alex Makarov**, while
  [`package.xml:7`](package.xml#L7) declares **`BSD`**. That mismatch is a thing to fix, not to repeat.
- This package was a **git submodule** — `https://github.com/astrizhkin/hoverboard-driver.git` — until commit
  `226137c` (2026-11-28) flattened it into the main repo, recording the submodule SHA `1c69bc08…`. The
  submodule URL had been changed on 2023-12-19 by `945e3f4` ("change repo of hoverboard driver").
- **All 33 commits touching this path are by `astrizhkin`.** Upstream's history is not in this checkout, so
  **the diff against upstream's current HEAD cannot be enumerated from this repository** — what follows is what
  the code shows, not a verified diff.
- Upstream's README (which this page replaces, keeping its facts) points at three things worth knowing: the
  firmware it needs, a **bipropellant-firmware branch** of the driver, and — relevant to the migration — an
  **upstream ROS 2 Humble branch** at `hoverboard-robotics/hoverboard-driver`. Whether that branch is usable is
  a question for the owner; it is at least a data point against "no ROS 2 driver exists".
- The upstream CI file is still in the tree
  ([`.github/workflows/main.yml`](.github/workflows/main.yml), triggering on `master`). It does not build our
  tree.
- Upstream built this for **Robaka**, its hoverboard + Jetson Nano platform, and upstream's README closes with
  a disclaimer worth keeping verbatim rather than rewriting: *"I bear **no responsibility** for any damage,
  direct or indirect, caused by using this project. Hoverboards are powerful and can be dangerous! Make sure
  you take all safety precautions!"* That is a statement about the hardware, and it is still true of ours.

## The firmware coupling — structural, not versioned

The protocol header says what it is based on: the Arduino sample of **Emanuel Feru's
`hoverboard-firmware-hack-FOC` firmware**
([`protocol.h:2-3`](include/hoverboard_driver/protocol.h#L2)), with `START_FRAME 0xABCD`
([`:8`](include/hoverboard_driver/protocol.h#L8)). Two fixed layouts:

- **command** (`8` bytes): `start`, `steer`, `speed`, `checksum`
  ([`:10-16`](include/hoverboard_driver/protocol.h#L10));
- **feedback** (`34` bytes): `start`, `cmd1`, `cmd2`, `speedR_meas`, `speedL_meas`, **`wheelR_cnt`,
  `wheelL_cnt`**, `currR_meas`, `currL_meas`, **`motorR_temp`, `motorL_temp`**, `batVoltage`, `boardTemp`,
  `cmdLed`, **`status`**, `checksum` ([`:18-35`](include/hoverboard_driver/protocol.h#L18)). The bolded fields
  are what the fork's firmware adds over the stock sample — upstream's README says exactly that: the firmware
  is "changed to report wheel odometry via serial protocol".

**There is no firmware version constant anywhere in this package.** The coupling is by *layout*: a frame is
accepted only when it is exactly `sizeof(SerialFeedback)` bytes and its checksum matches
([`hoverboard.cpp:182-191`](src/hoverboard.cpp#L182)), and the checksum is a plain **XOR of every field**
([`:183-189`](src/hoverboard.cpp#L183)). A firmware that reorders or adds a field is silently rejected frame
after frame — the only symptom is *"Hoverboard checksum mismatch"*
([`:223`](src/hoverboard.cpp#L223)). The commit history is full of "new driver version" / "update driver
version" messages, which is what a layout-coupled dependency looks like in a log.

> **The command mapping is a fork deviation, and it is the one that would break a re-take.**
> [`hoverboard.cpp:260-263`](src/hoverboard.cpp#L260) puts the **left wheel** in `command.steer` and the
> **right wheel** in `command.speed`, with the differential steer/speed computation commented out just above
> ([`:256-258`](src/hoverboard.cpp#L256)). The firmware's `steer`/`speed` fields normally mean a mix; here they
> are raw per-wheel setpoints in RPM.

Serial is **115200 baud, 10 ms timeout**, and the port is reopened on every read cycle
([`hoverboard.cpp:88-101`](src/hoverboard.cpp#L88), [`:106`](src/hoverboard.cpp#L106)) — so a board that
disappears and returns recovers without a restart. Failing to open at startup is `ROS_FATAL` and the node
exits ([`main.cpp:12-15`](src/main.cpp#L12)).

## The parameter surface — three parameters, and a `.cfg` that is not live

| parameter | required | read at |
|---|---|---|
| `joints` | **yes**, and must be exactly two names | [`hoverboard.cpp:13-20`](src/hoverboard.cpp#L13) |
| `direction` | **yes** — `shutdownIfError` | [`:50-51`](src/hoverboard.cpp#L50) |
| `port` | no — defaults to `/dev/ttyTHS1` | [`:54-59`](src/hoverboard.cpp#L54) |

Two more are read **only under `ENABLE_PID`**, which is **commented out** at
[`hoverboard.h:18`](include/hoverboard_driver/hoverboard.h#L18):
`velocity_controller/wheel_radius` and `velocity_controller/linear/x/max_velocity`
([`hoverboard.cpp:46-49`](src/hoverboard.cpp#L46)).

> **`config/Hoverboard.cfg` contributes 7 `dynamic_reconfigure` parameters — `f`, `p`, `i`, `d`,
> `i_clamp_min`, `i_clamp_max`, `antiwindup`
> ([`Hoverboard.cfg:10-16`](config/Hoverboard.cfg#L10)) — and none of them is read at runtime in the shipped
> build.** The only `dynamic_reconfigure::Server` in the package is the typedef inside the PID class
> ([`pid.h:129`](include/hoverboard_driver/pid.h#L129)), and `pid.h`/`pid.cpp` are used only under `ENABLE_PID`
> ([`hoverboard.h:79-81`](include/hoverboard_driver/hoverboard.h#L79),
> [`hoverboard.cpp:70-78,240-253`](src/hoverboard.cpp#L70)). The generator still runs at build time
> ([`CMakeLists.txt:21`](CMakeLists.txt#L21)), so the parameters appear in the census and in `rqt_reconfigure`
> and do nothing. **Not verified at runtime** — but the `#ifdef` is unambiguous, and it means 7 of the
> parameters counted across the seven `.cfg` files are dead as shipped.

Production values are in
[`hoverboard4x4.yaml`](../../open_mower/params/hardware_specific/STRIGA/hoverboard4x4.yaml): rear on
`/dev/ttyAMA2`, front on `/dev/ttyAMA3`, joints named `rear_left_wheel` / `rear_right_wheel` /
`front_left_wheel` / `front_right_wheel`. The controller side is
[`drive4x4.yaml`](../../open_mower/params/hardware_specific/STRIGA/drive4x4.yaml): `diff_drive_controller` at
**10 Hz**, `cmd_vel_timeout: 0.5`, `base_frame_id: base_link`,
`allow_multiple_cmd_vel_publishers: false`, `enable_odom_tf: false`, `odom_frame_id: /rear_raw_odom` and
`/front_raw_odom`, limits 1.0 m/s and 6.28 rad/s, wheel geometry from `OM_WHEEL_RADIUS_M` /
`OM_WHEEL_SEPARATION_M`
([`:22-23`](../../open_mower/params/hardware_specific/STRIGA/drive4x4.yaml#L22)). The package's own
[`config/hardware.yaml`](config/hardware.yaml) and [`config/controllers.yaml`](config/controllers.yaml) are
upstream's single-board examples (`left_wheel`/`right_wheel`, `/raw_odom`) and are **not loaded by any launch
file in this repository**.

## What it publishes, and what feeds it

- **`~/state`** — `hoverboard_driver/HoverboardStateStamped`, queue 3, published from the 50 Hz main loop
  ([`main.cpp:22-48`](src/main.cpp#L22)). `connection_state` is `CONNECTED`, or `CONNECTED_ONEWAY` when the
  board's own `STATUS_CONN_TIMEOUT` bit is set
  ([`:31-33`](src/main.cpp#L31)), or `DISCONNECTED` after **1 s** with no valid frame
  ([`:38-47`](src/main.cpp#L38)).
- **into `ros_control`**: joint position (radians) and velocity (rad/s) for the two joints
  ([`hoverboard.cpp:203-204,325-326`](src/hoverboard.cpp#L203)); velocity commands come back from
  `velocity_controller` and are converted rad/s → RPM on every loop iteration
  ([`:246-263`](src/hoverboard.cpp#L246)).
- **`joint_states`** in each namespace, from `joint_publisher` (`joint_state_controller`, 10 Hz). **Nothing in
  the product consumes it** — [`_move_base.launch.py`](../../open_mower/launch/include/_move_base.launch.py)
  remaps `joint_states` to `different_joint_states`.
- **subscribes to nothing itself.** Motion enters through `velocity_controller/cmd_vel` ← `/cmd_vel_safe`.
- The state topic's consumer is `mower_comms`: `HoverboardDrive` subscribes to
  `/front/hoverboard_driver/state` and `/rear/hoverboard_driver/state`
  ([`HoverboardDrive.hpp:18-25`](../../mower_comms/src/HoverboardDrive.hpp#L18)) and maps the board's
  `status` bits into `xesc_msgs` fault constants
  ([`:45-56`](../../mower_comms/src/HoverboardDrive.hpp#L45)) — see the
  [`xesc_ros` family page](../xesc_ros/README.md) for why those bits are cross-stack.

## The wheel-odometry path — and it is not the one you would guess

`xbot_positioning` does **not** read `velocity_controller/odom`. The chain is:

1. `hoverboard_driver` unwraps the 16-bit wheel counters — `TICKS_PER_ROTATION 90`, counters run `0…9000`,
   wrap thresholds 2700/6300 from the 0.3/0.7 factors
   ([`config.h:5-10`](include/hoverboard_driver/config.h#L5),
   [`hoverboard.cpp:280-292`](src/hoverboard.cpp#L280)) — accumulates them across wraps, and converts to
   radians ([`:325-326`](src/hoverboard.cpp#L325)).
2. It **re-baselines on board restart**: if more than 0.2 s passed since the last frame and both counters are
   near zero, the accumulated reference is reset
   ([`:300-307`](src/hoverboard.cpp#L300)). The comment says why: the board zeroes its ticks on restart, and
   without this the robot is "suddenly lost".
3. Those radians leave as `HoverboardState.wheelL_cnt` / `wheelR_cnt`
   ([`msg/HoverboardState.msg:33-35`](msg/HoverboardState.msg#L33)).
4. `mower_comms` reads them through `HoverboardDrive::getWheelPosition`
   ([`HoverboardDrive.hpp:272-275`](../../mower_comms/src/HoverboardDrive.hpp#L272)) and computes
   `/mower/measured_vel` by averaging front and rear per side, then the differential
   ([`mower_comms.cpp:497-537`](../../mower_comms/src/mower_comms.cpp#L497)).
5. `xbot_positioning` consumes that as `~twist_in`
   ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py),
   [`xbot_positioning.cpp:577`](../xbot_positioning/src/xbot_positioning.cpp#L577)).

The `diff_drive_controller` odom topics are published (`/front_raw_odom`, `/rear_raw_odom` frames, no TF) but
**not subscribed in the shipped build**: the subscriptions to `/front|rear/velocity_controller/odom` sit inside
`#ifdef HOVERBOARD_ODOM`, and that define is commented out
([`mower_comms.cpp:20`](../../mower_comms/src/mower_comms.cpp#L20),
[` :1255-1259`](../../mower_comms/src/mower_comms.cpp#L1255)). The same is true in the simulator. So the
`velocity_controller`'s odometry is currently a diagnostic, not an input.

## Hazards

- **`status.rpm = 0` unconditionally** for every wheel on this stack
  ([`HoverboardDrive.hpp:41`](../../mower_comms/src/HoverboardDrive.hpp#L41)). A zero that looks like a reading
  is worse than a gap — same class as the `xesc_2040` `rpm` finding.
- `direction` is required but never range-checked; a wrong sign silently mirrors odometry and commands.
- `write()` transmits a command every 50 Hz loop **even when no fresh serial data arrived**
  ([`hoverboard.cpp:234-274`](src/hoverboard.cpp#L234)); a silent board keeps receiving setpoints until the
  state goes `DISCONNECTED` a second later.
- `control_toolbox` is a declared dependency
  ([`package.xml:13,25`](package.xml#L13)) used only by the compiled-out PID
  ([`pid.h:9`](include/hoverboard_driver/pid.h#L9)) — dead in the shipped build, like `pluginlib` in the
  [`xesc_ros`](../xesc_ros/README.md) family.
- `LICENSE` says MIT, `package.xml` says BSD.
- `serial` has no ROS 2 target, so the transport needs replacing regardless of the `ros_control` shape.

## What taking upstream again would cost

Everything above that is *ours*: the left/right-through-`steer`/`speed` command mapping; the `status` word and
the 14 status bits in [`HoverboardState.msg:2-18`](msg/HoverboardState.msg#L2) (and therefore the fault mapping
`mower_comms` and the safety supervisor rely on); the motor-temperature fields and the scaling of
`batVoltage`/`boardTemp`/currents ([`hoverboard.cpp:192-199`](src/hoverboard.cpp#L192)); the encoder
re-baseline on board restart; the `joints` parameterisation (upstream's example config hardcodes
`left_wheel`/`right_wheel`, and two boards on one robot need distinct names); the `direction` correction; and
the `CONNECTED_ONEWAY` state — that enum is ours, with upstream's `WAITING_FOR_FW` still visible as a
commented-out line ([`msg/HoverboardState.msg:21-24`](msg/HoverboardState.msg#L21)).

What taking upstream again would buy: upstream's fixes since the fork, and possibly the Humble branch. That
trade is the owner's to make, and it should be made with the list above in hand rather than from the upstream
README.
