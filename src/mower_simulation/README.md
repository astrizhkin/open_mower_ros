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
- **IMU**: `sensor_msgs::Imu` on `imu/data_raw` ([`:406`](src/mower_comms_sim.cpp#L406)). **Corrected on the
  follow-up pass:** the real producer of that topic is **`mower_comms` itself**
  ([`mower_comms.cpp:1228`](../mower_comms/src/mower_comms.cpp#L1228)), not the GPS receiver — the receiver
  advertises `imu` in its own private namespace
  ([`driver_gps_node.cpp:484`](../lib/xbot_driver_gps/src/driver_gps_node.cpp#L484)) and nothing remaps it onto
  `/imu/data_raw`. So this really is a like-for-like comparison against the node it replaces, which is what the
  table below relies on.
- **`cmd_vel_safe`**: published by the simulator ([`:407`](src/mower_comms_sim.cpp#L407)) — **and no node in this
  repository publishes `/cmd_vel_safe` in the real graph**, as
  [the `odrive_ros_control` page](../lib/ros_odrive/odrive_ros_control/README.md) records. So a simulation-driven
  test of the ros_control drive path sees a producer that the shipped machine does not have. That is the single
  most consequential divergence on this page.

## `ESCStatus`, `HighLevelStatus` and `Imu`, field by field

The table above covers `Status`, USS and Contact. This closes the three I left open. **Nothing here was run**:
every row is read from source, and where a value is derived I say what it is derived from.

### `ESCStatus` — five identical copies, and two of them are non-zero constants

The simulator has **one** fill and applies it to **all five** ESC fields — four wheels **and the blade**
([`mower_comms_sim.cpp:215-219`](src/mower_comms_sim.cpp#L215)):

| field | real producer ([`mower_comms.cpp`](../mower_comms/src/mower_comms.cpp)) | sim ([`:147-154`](src/mower_comms_sim.cpp#L147)) | observable in sim? |
|---|---|---|---|
| `status` | derived from the xESC fault code: `OFF` when `esc_power` is false (`:305`), `DISCONNECTED` (`:310`), `ERROR` (`:314`), `OK` (`:317`), `OVERHEATED` on either over-temp bit (`:320-324`) | **`ESC_STATUS_OK`, always** | **No.** `DISCONNECTED`, `ERROR`, `OVERHEATED`, `STALLED`, `SLIP` can never appear. |
| `temperature_motor` | `vesc_status.state.temperature_motor` (`:331`) | **`40`, always** | **No — and this is the trap.** It is not zero, it is a plausible reading. |
| `temperature_pcb` | `vesc_status.state.temperature_pcb` (`:332`) | **`45`, always** | **No.** Same shape. |
| `rpm` | `vesc_status.state.rpm` (`:329`) | **`0`, always** | **No.** See the consequence below. |
| `tacho` | `vesc_status.state.tacho` (`:328`) | `0`, always | No. |
| `current` | `vesc_status.state.current_input` (`:330`) | `0`, always | No. |
| `xesc_status` | the raw fault bits, OR-ed across an axle (`:482-483`) | **never assigned** — default-initialised | No. |

Two consequences that are not stylistic:

- **`rpm = 0` while `mow_enabled = true`.** `mower_logic` implements a genuine safety check: with
  `enable_mower` set and commanded blade power above zero, `mow_esc_status.rpm < 1000` sustained for 10 s raises
  `EMERGENCY_ESC` with reason *"mower blade low RPM"*
  ([`mower_logic.cpp:606-621`](../mower_logic/src/mower_logic/mower_logic.cpp#L606)). The simulator reports
  `mow_enabled = true` ([`mower_comms_sim.cpp:172`](src/mower_comms_sim.cpp#L172)) and `rpm = 0`
  ([`:151`](src/mower_comms_sim.cpp#L151)) at the same time. **I did not run this, so I am not reporting an
  observed trip** — the statement is that the two fields the check reads are hard-coded to values on opposite
  sides of it, and one mowing sim run settles it either way.
- **`fillEscStatus` ignores `esc_power`.** The real node's first branch is `esc_power == false → ESC_STATUS_OFF`
  ([`mower_comms.cpp:305`](../mower_comms/src/mower_comms.cpp#L305)), and `esc_power` is the one `Status` field
  the simulator *does* derive ([`mower_comms_sim.cpp:165`](src/mower_comms_sim.cpp#L165)). So in the simulator the
  ESCs report **OK while the board is de-energised** — a state the real node represents explicitly and the sim
  cannot.
- **Two of `mower_logic`'s emergencies read exactly the fields the sim pins.** The over-temperature emergency
  fires if **any** of the five ESC fields reports `ESC_STATUS_OVERHEATED`
  ([`mower_logic.cpp:594-601`](../mower_logic/src/mower_logic/mower_logic.cpp#L594)) — and those are the same five
  fields the simulator fills with one constant, so it can never fire. The motor-control-error emergency is a
  **`<=` comparison**: `status <= ESC_STATUS_ERROR` on all five fields
  ([`:575-579`](../mower_logic/src/mower_logic/mower_logic.cpp#L575)), which because `DISCONNECTED = 99` and
  `ERROR = 100` catches **a disconnected ESC as well as a faulted one**. The sim's constant `ESC_STATUS_OK = 200`
  never satisfies it. **A disconnected wheel is the most ordinary real fault there is, and the simulator has no
  state in which it can be seen.** A sim run that never raises an ESC emergency is therefore not evidence that
  any of these emergencies works.

### `HighLevelStatus` — not produced by either comms node, but several of its fields are downstream of the constants

**Ownership first, because the framing matters:** `HighLevelStatus` is published by **`mower_logic`**, not by
`mower_comms` or the simulator. The simulator only **consumes** it
([`mower_comms_sim.cpp:413`](src/mower_comms_sim.cpp#L413)) and uses one field — `state` — to derive `esc_power`
([`:165`](src/mower_comms_sim.cpp#L165)). So there is no sim-vs-real diff for the message itself. **The diff is in
what `mower_logic` computes from it**, and that is where a green sim run stops being evidence:

| `HighLevelStatus` field | computed by `mower_logic` from | value in a sim run |
|---|---|---|
| `emergency` | `last_status.emergency` ([`mower_logic.cpp:492`](../mower_logic/src/mower_logic/mower_logic.cpp#L492)) | **genuinely modelled** — see the correction below |
| `is_charging` | `last_status.charging` ([`:493`](../mower_logic/src/mower_logic/mower_logic.cpp#L493)) | **`false`, always** — the sim hard-codes `charging = false` ([`mower_comms_sim.cpp:163`](src/mower_comms_sim.cpp#L163)) |
| `battery_percent` | `last_status.battery_soc`, clamped to 0–100 ([`:728-734`](../mower_logic/src/mower_logic/mower_logic.cpp#L728)) | **95, always** ([`mower_comms_sim.cpp:211`](src/mower_comms_sim.cpp#L211)) — so the `battery_shutdown_soc` branch ([`:748`](../mower_logic/src/mower_logic/mower_logic.cpp#L748)) can never fire in sim |
| `gps_quality_percent` | the positioning estimate, with `0` and **`-1`** sentinels ([`:668-685`](../mower_logic/src/mower_logic/mower_logic.cpp#L668)) | derived from the fake pose that `mower_simulation` publishes — see [the `xbot_positioning` page](../lib/xbot_positioning/README.md) |
| `current_area` / `current_path` / `current_pose_index` | `MowingBehavior::INSTANCE` ([`:427-438`](../mower_logic/src/mower_logic/mower_logic.cpp#L427)), **`-1` when not mowing** ([`:443-445`](../mower_logic/src/mower_logic/mower_logic.cpp#L443)) | real — these come from the behaviour, not from the comms stand-in |
| `state`, `state_name`, `sub_state_name` | the current behaviour ([`:449-456`](../mower_logic/src/mower_logic/mower_logic.cpp#L449)) | real; the packed `state` word and its sentinels are owned by [the `mower_msgs` page](../mower_msgs/README.md) |

**A correction to my own earlier paragraph on this page.** I wrote that `Status`'s fields are constants, and read
as a whole that sentence over-reaches. `publishStatus()` continues past where I quoted it and sets
`emergency = isEmergency()` and `temporary_emergency = isTemporaryEmergency()`
([`mower_comms_sim.cpp:205-206`](src/mower_comms_sim.cpp#L205)) from a per-bit model that the service handlers
drive, with durations and auto-reset on expiry ([`:110-115`](src/mower_comms_sim.cpp#L110)). **Those two fields
are genuinely modelled, and the emergency semantics are the most faithful part of the simulator.** The constants
are the *timeout and fault* flags (`uss_timeout`, `imu_timeout`, `bms_timeout`, `ll_timeout`, `battery_empty`,
`rain_detected`, `mower_status`, `mow_enabled`) and the battery numbers
(`v_battery = 39.0`, `v_charge = 0.0`, `battery_soc = 95`, [`:208-211`](src/mower_comms_sim.cpp#L208)).

### `Imu` — the gyro is a copy of the command, so it cannot disagree with it

| field | real producer ([`mower_comms.cpp:998-1008`](../mower_comms/src/mower_comms.cpp#L998)) | sim ([`mower_comms_sim.cpp:317-327`](src/mower_comms_sim.cpp#L317)) | observable in sim? |
|---|---|---|---|
| `linear_acceleration.x`, `.y` | `imu->acceleration_mss[]` through the per-axis index and sign multipliers | **`0`, always** | No lateral or longitudinal acceleration ever appears. |
| `linear_acceleration.z` | same | **`9.8`, always** | A constant gravity vector. |
| `angular_velocity.x`, `.y` | `imu->gyro_rads[]` with the same remapping | **`0`, always** | No roll or pitch rate. |
| `angular_velocity.z` | `imu->gyro_rads[]` | **`last_cmd_vel_safe.angular.z`** — the simulator's own commanded yaw rate | **No, and this is the important one.** |
| `orientation` | never set | never set | — |
| all three covariance arrays | **never set** | **never set** | — |

- **The gyro is feedback, not a sensor.** `angular_velocity.z` is the yaw rate the simulator decided to command
  ([`:325`](src/mower_comms_sim.cpp#L325)), echoed straight back. Any test that asks *"does the estimator notice
  when measured rotation disagrees with commanded rotation"* is **vacuous in this simulation** — by construction
  the two always agree.
- **The axis remapping is not exercised.** The real node routes each axis through `imu_accel_idx` /
  `imu_accel_multiplier` / `imu_gyro_idx` / `imu_gyro_multiplier`, set by the `imu_accel_axes` / `imu_gyro_axes`
  parameters — which are **commented out** in the sim launch
  ([`_comms_sim.launch:14-15`](../open_mower/launch/include/_comms_sim.launch#L14)). A wrong axis mapping is one of
  the easier ways to break a real machine, and the simulator has no path that can reveal it.
- **The unset covariances are *not* a sim artefact** — the real node leaves them unset too, so this is a shared
  property rather than a divergence. Worth recording anyway, because under the REP-103 convention the "unknown"
  marker is `-1` in the leading diagonal, and an all-zero array reads as *zero uncertainty*. Both the real and
  the simulated stream have that problem; only a real machine can show what consumers do with it.
- **The `imu_timeout` flag is derived from this message's own stamp in the real node**
  ([`mower_comms.cpp:404`](../mower_comms/src/mower_comms.cpp#L404)) and hard-coded `false` in the sim
  ([`mower_comms_sim.cpp:168`](src/mower_comms_sim.cpp#L168)) — so the sim cannot demonstrate the failure mode the
  flag exists for. Consumers are `xbot_positioning` ([`xbot_positioning.cpp:576`](../lib/xbot_positioning/src/xbot_positioning.cpp#L576))
  and the antislip layer ([`antislip.cpp:155`](../mower_comms/src/antislip.cpp#L155)), both remapped to
  `/imu/data_raw` (`_localization.launch:3`, `_comms.launch:20`).

### What a green sim run is, and is not, evidence about

Pulling the three tables together: a sim run is evidence about **behaviour transitions, the action registry, the
planner, the emergency-bit model, and the `HighLevelStatus` fields derived from the behaviour**. It is **not**
evidence about any ESC telemetry, any battery state, any timeout flag, any IMU axis except commanded yaw, or the
`is_charging` and `battery_percent` numbers an operator sees in the app. Acceptance pages that quote those
numbers from a sim run are quoting constants, and should say so.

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
