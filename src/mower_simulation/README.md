# mower_simulation — two executables, two different simulations, and a status message made of constants

**Tier: contract.** Replaces the 7-line README, whose one useful claim is worth keeping and qualifying:
*"The simulated mower subscribes to the same topics as the real mower and publishes the same data. It basically
replaces the mower_comms node"* ([`README.md:5`](README.md#L5)). **That is true of one of this package's two
executables and not the other**, and the shipped launch graphs run different ones.

## The package has two nodes, and they are not the same simulation

| | `mower_comms_sim` (441 lines) | `mower_simulation` (271 lines) |
|---|---|---|
| stands in for | **`mower_comms`** — same node name, same parameter block | the **low-level board + positioning**, plus a `mobile_robot_simulator` partner |
| started by | [`open_mower.launch:7`](../open_mower/launch/open_mower.launch#L7) →
[`_comms_sim.launch:8`](../open_mower/launch/include/_comms_sim.launch#L8) when `OM_HW_SIMULATION` is true |
[`launch/_mower_simulation.launch:10`](launch/_mower_simulation.launch#L10), included by
[`sim_mower_logic.launch:6`](../open_mower/launch/sim_mower_logic.launch#L6) and
[`sim_navigation.launch:5`](../open_mower/launch/sim_navigation.launch#L5) |
| node name on the wire | **`mower_comms`** — `rosnode list` never shows `mower_comms_sim` | `mower_simulation` |
| dynamic_reconfigure | **none** | `dynamic_reconfigure::Server<MowerSimulationConfig>`
([`mower_simulation.cpp:216`](src/mower_simulation.cpp#L216)) — the 8 parameters live **here** |
| publishes `mower/status` | [`mower_comms_sim.cpp:400`](src/mower_comms_sim.cpp#L400) |
[`mower_simulation.cpp:254`](src/mower_simulation.cpp#L254) |
| serves `mower_service/mow_enabled` and `mower_service/emergency` | [`:410-411`](src/mower_comms_sim.cpp#L410) |
[`:260-262`](src/mower_simulation.cpp#L260) |

**Both nodes publish `mower/status` and both serve the same two services.** In the shipped graphs they never
co-occur — `sim_mower_logic.launch` / `sim_navigation.launch` do not include `_comms_sim.launch`, and
`open_mower.launch` does not include `_mower_simulation.launch` — so this is **not** a live collision. It is a
trap for anyone who combines the two graphs, and it is the reason the README's "replaces the mower_comms node"
needs the qualifier above. The node-name contract is already covered on
[the `open_mower` page](../open_mower/README.md); the service/topic surface is owned by
[the `mower_msgs` page](../mower_msgs/README.md) — **this page owns the sim-vs-real divergence below.**

## The core hazard: `mower_comms_sim`'s `Status` is a wall of constants

`publishStatus()` in the `mower_comms` stand-in fills the message like this
([`mower_comms_sim.cpp:156`](src/mower_comms_sim.cpp#L156), body quoted in order):

| field | sim value | kind |
|---|---|---|
| `mower_status` | `MOWER_STATUS_OK` | **constant** |
| `raspberry_pi_power` | `true` | **constant** |
| `charging` | `false` | **constant** |
| `esc_power` | `last_high_level_status.state != HIGH_LEVEL_STATE_IDLE` | **derived** — the only one, and the comment says *"simulate low level board reaction to high level status IDLE"* |
| `rain_detected` | `false` | **constant** |
| `uss_timeout` | `false` | **constant** |
| `imu_timeout` | `false` | **constant** |
| `battery_empty` | `false` | **constant** |
| `bms_timeout` | `false` | **constant** |
| `ll_timeout` | `false` | **constant** |
| `mow_enabled` | `true` | **constant** |

**Every timeout and fault flag in the message is hard-coded to the healthy value.** This is worse than the "a zero
that means *not measured*" problem [the `mower_msgs` page](../mower_msgs/README.md) records: here the field does
not read zero, it reads **healthy**. A test built on this node cannot observe a USS timeout, an IMU timeout, a BMS
timeout, a low-level timeout, a flat battery, rain, or a mower that is not enabled — because the node has no way
to report any of them.

The sensor streams are constants too, in the same way:

- **USS**: five `sensor_msgs::Range` messages, `range = 2.5` with the source comment *"fake uss range"*,
  `field_of_view = 60°`, `min_range = 0.0`, `max_range = 2.55`, `radiation_type = ULTRASOUND`, frames
  `uss_0…uss_4` ([`mower_comms_sim.cpp:156+`](src/mower_comms_sim.cpp#L156), publisher
  [`:401`](src/mower_comms_sim.cpp#L401)). **A constant 2.5 m is "nothing there"**, so the USS slowdown path can
  never trigger in this simulation.
- **Contact / bumper**: four `contact_sensor_layer::Contact` messages with **`is_active = false`**, frames
  `contact_0…contact_3` ([`:402`](src/mower_comms_sim.cpp#L402)). **The bumper can never fire**, so
  [the `contact_sensor_layer` page](../lib/navigation_layers/contact_sensor_layer/README.md) describes a plugin
  whose input is hard-wired off in the only simulation that runs it.
- **IMU**: `sensor_msgs::Imu` on `imu/data_raw` ([`:406`](src/mower_comms_sim.cpp#L406)) — the same topic the real
  receiver's IMU uses, per [the `xbot_driver_gps` page](../lib/xbot_driver_gps/README.md).
- **`cmd_vel_safe`**: published by the simulator ([`:407`](src/mower_comms_sim.cpp#L407)) — **and no node in this
  repository publishes `/cmd_vel_safe` in the real graph**, which the ODrive page records. So a simulation-driven
  test of the ros_control drive path sees a producer that the shipped machine does not have. That is the single
  most consequential divergence on this page.

**What I did not compare on this pass, stated as a gap rather than a zero:** a field-by-field diff of
`ESCStatus`, `HighLevelStatus` and `Imu` between `mower_comms` and `mower_comms_sim`. The table above covers
`Status`, USS and Contact, which is where the safety flags live; the remaining three need the same treatment and
should be added here rather than guessed at.

## The 8 `dynamic_reconfigure` parameters — and which node owns them

All eight are on **`mower_simulation`**, not on the `mower_comms` stand-in
([`cfg/MowerSimulation.cfg:7-14`](cfg/MowerSimulation.cfg#L7)):

| parameter | default | range | what it drives |
|---|---|---|---|
| `battery_voltage` | 36 | 0–72 | `Status.v_battery` ([`mower_simulation.cpp:118`](src/mower_simulation.cpp#L118)) and, when docked, `v_charge = battery_voltage + 0.2` ([`:130`](src/mower_simulation.cpp#L130)) — a **magic +0.2 V** |
| `temperature_mower` | 40 | 0–100 | `mow_esc_status.temperature_motor` ([`:108`](src/mower_simulation.cpp#L108)) — **the `.cfg` description string is *"battery voltage"***, a copy-paste error that will show up in any reconfigure GUI ([`cfg:8`](cfg/MowerSimulation.cfg#L8)) |
| `is_charging` | false | — | `v_charge` when not docked ([`:133`](src/mower_simulation.cpp#L133)) |
| `mower_error` | false | — | `mow_esc_status.status = ESC_STATUS_ERROR` ([`:110`](src/mower_simulation.cpp#L110)) |
| `mower_running` | false | — | `mow_enabled` and `ESC_STATUS_RUNNING` ([`:106,114`](src/mower_simulation.cpp#L106)) |
| `wheels_stalled` | false | — | `:135` |
| `emergency_stop` | false | — | publishes a **zero twist** instead of the last command ([`:91-101`](src/mower_simulation.cpp#L91)) and sets `Status.emergency` ([`:146`](src/mower_simulation.cpp#L146)) |
| `rain` | false | — | `rain_detected` ([`:107`](src/mower_simulation.cpp#L107)) |

**Census note:** these 8 are part of the settled 134-parameter census (counted with `\.add(` excluding
`add_group`, not `gen.add`). And because **no `dynamic_reconfigure` spawner exists anywhere in the launch tree**,
the defaults above are what you get unless something else sets them — which brings us to the next section.

## The services write into the reconfigure config, and one of them reads inverted

`mower_simulation` does not just read its config; its **service handlers write it**:

```cpp
config.mower_running   = req.mow_enabled;   // :61
config.emergency_stop  = req.set_reset;     // :67
```
([`mower_simulation.cpp:61,67`](src/mower_simulation.cpp#L61))

`config.emergency_stop = req.set_reset` **reads as inverted**: a *reset* request sets an emergency stop. Startup
also forces `config.emergency_stop = true` ([`:252`](src/mower_simulation.cpp#L252)). **I did not run this, so I
am not calling it a defect** — the statement is that the assignment's polarity is the opposite of what the field
name suggests, and settling it means one `rosservice call mower_service/emergency` against a running sim.

By contrast, the `mower_comms` stand-in keeps emergency state itself, with a per-bit model that mirrors the real
node's intent: `EMERGENCY_ALL` recurses over bits 0–7 ([`mower_comms_sim.cpp:263-271`](src/mower_comms_sim.cpp#L263)),
an **infinite-duration high-level emergency is not overridden** by a later finite one
([`:273-277`](src/mower_comms_sim.cpp#L273)), and `duration.isZero()` means "until cleared"
([`:282-283`](src/mower_comms_sim.cpp#L282)). That behaviour is worth knowing because it is the only place the
emergency-bit semantics are readable without hardware.

## Parameters the `mower_comms` stand-in requires

`mower_comms_sim` reads **seven** private parameters and fails without them
([`mower_comms_sim.cpp:371-420`](src/mower_comms_sim.cpp#L371)): `wheel_radius_m`, `wheel_separation_m`,
`mower_esc_enabled`, `initial_pose_x`, `initial_pose_y`, `initial_pose_z`, `initial_pose_yaw`. The launch supplies
them from **`$(env)` with no default** — `OM_WHEEL_RADIUS_M`, `OM_WHEEL_SEPARATION_M`, `OM_ENABLE_MOWER`
([`_comms_sim.launch:11-16`](../open_mower/launch/include/_comms_sim.launch#L11)) — and loads the **same**
`params/hardware_specific/$(env OM_BODY)/comms_params.yaml` block the real node loads, or
`$(env PARAMS_PATH)/$(env OM_EXT_COMMS_PARAMS)` when that is set
([`:9-10`](../open_mower/launch/include/_comms_sim.launch#L9)). **So the sim inherits the real parameter seam**,
which is good for fidelity and means a parameter typo fails the sim exactly as it fails the robot. The fixed
starting pose is `x=0, y=3, z=30, yaw=0` ([`:18-21`](../open_mower/launch/include/_comms_sim.launch#L18)).

## What is stubbed, and what that means for a test that looks like it covers it

There is **no low-level board, no ESC, no radio, no GPS** in either node. Concretely:
`_comms_sim.launch:24` comments out the GPS include, and `mower_simulation` **impersonates positioning** — it
publishes `/xbot_positioning/xb_pose` ([`mower_simulation.cpp:256`](src/mower_simulation.cpp#L256)), serves
`xbot_positioning/set_robot_pose` and `set_gps_state` ([`:261-263`](src/mower_simulation.cpp#L261)), and publishes
`initialpose` ([`:221`](src/mower_simulation.cpp#L221)) — while `mower_comms_sim` **calls**
`xbot_positioning/set_robot_pose` ([`mower_comms_sim.cpp:404`](src/mower_comms_sim.cpp#L404)). So in the sim graph
the positioning contract is closed **between two sim nodes**, and [the `xbot_positioning`
page](../lib/xbot_positioning/README.md) describes a node that is not present. Docking presence is a plain
**0.25 m** distance test against `mower_map_service/get_docking_point`
([`:122`](src/mower_simulation.cpp#L122), [`:219`](src/mower_simulation.cpp#L219)).

## ROS 2 — this is the harness, and it is the precondition for the fixtures

The simulator is the **first thing worth porting**, because every other port step needs a way to be tested without
hardware — including the fixture tests for the 134-parameter census and the 31-key action registry. What it would
take, in order of cost:

1. **`mower_comms_sim` ports almost mechanically** — it is one node, plain `roscpp`, no plugins.
2. **The `Status`-of-constants problem should be fixed during the port, not after.** A simulator that reports
   every fault flag healthy cannot be the harness for testing fault handling; making those fields settable is what
   turns this package into a test rig. The eight `MowerSimulation.cfg` knobs are the precedent for how to do it —
   and they are on the wrong node today.
3. **`/cmd_vel_safe` needs a decision**: either the sim stops publishing a topic the real graph has no producer
   for, or the real graph gains one. Either way the two must match before sim-derived tests are trusted for the
   drive path.
4. `mobile_robot_simulator` is an external dependency
   ([`_mower_simulation.launch:3-8`](launch/_mower_simulation.launch#L3)) and would need a ROS 2 equivalent or a
   replacement.
