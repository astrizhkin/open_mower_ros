# mower_comms

**TIER: contract.** This package owns the boundary between ROS and the low-level boards, and it owns the
one bidirectional configuration loop in the system. Everything below was read from the files linked; line
numbers are from `HW_0.1.X_ROS2`.

The single sentence that matters most: **`mower_comms` is the safety gate.** Every twist in the system —
navigation, logic, teleop, ultrasonic slowdown, anti-slip — is muxed to `/cmd_vel` and arrives here; this
node is the only thing that decides whether it reaches the wheels, and the wheel controllers are wired to
**nothing else**.

---

## What it is

The ROS ↔ sensorboard/ESC bridge: it talks to the low-level (sensorboard) MCU over one serial line, turns
the board's status into `mower_msgs/Status` plus raw sensor topics, and forwards commanded velocity to the
wheel drive controllers after applying emergency and timeout gates. It is also the only package that
**writes back** into `mower_logic`'s configuration.

There is no upstream ROS 2 equivalent of this package. Nobody else can document it for us, and nobody else
will port it.

## Executables

| executable | built at | runs in production? | what it is |
|---|---|---|---|
| `mower_comms` | [`CMakeLists.txt:171`](CMakeLists.txt#L171) | **yes** — [`_comms.launch:8-17`](../open_mower/launch/include/_comms.launch#L8) | the bridge described here |
| `antislip` | [`CMakeLists.txt:179`](CMakeLists.txt#L179) | **yes** — [`_comms.launch:19-23`](../open_mower/launch/include/_comms.launch#L19) | slip detector; publishes a capped twist on `/antislip_vel` |
| `uss_slowdown_costmap` | [`CMakeLists.txt:191`](CMakeLists.txt#L191) | **yes** — [`_comms.launch:28-32`](../open_mower/launch/include/_comms.launch#L28) | time-to-collision slowdown from the fused ultrasonic costmap |
| `uss_slowdown` | [`CMakeLists.txt:185`](CMakeLists.txt#L185) | **no** — commented out at [`_comms.launch:33-44`](../open_mower/launch/include/_comms.launch#L33) | the older raw-range version; kept as the choose-one alternative (see its header comment) |

`uss_slowdown` and `uss_slowdown_costmap` both publish `/uss_vel` and are **mutually exclusive by
construction** — see [`uss_slowdown_costmap.cpp:1-12`](src/uss_slowdown_costmap.cpp#L1). Only the
costmap one is started.

## The velocity path — read this before touching anything

```
nav_vel (prio 10) ┐
antislip_vel (50) ├─ twist_mux ─→ /cmd_vel ─→ mower_comms (subscribe, :1237)
uss_vel (70)      │                              │  emergency? timeout? → zero it
logic_vel (100)   ┘                              ↓
                                        cmd_vel_safe (:1232, published :259)
                                               │  remapped, nowhere else consumed by the drives
                                               ↓
                          /front/velocity_controller/cmd_vel
                          /rear/velocity_controller/cmd_vel
```

Priorities and timeouts are in the entries under `topics:` — `navigation`, `antislip`, `uss`, `logic` —
in [`twist_mux_topics.yaml`](../open_mower/params/twist_mux_topics.yaml) (`nav_vel` 10,
`antislip_vel` 50, `uss_vel` 70, `logic_vel` 100); the mux output is remapped to `/cmd_vel` at
`../open_mower/launch/open_mower.launch:81`.

**The message type on this path is a setting, not a property of `mower_comms`.** From `nav_vel` through
`/cmd_vel` to `cmd_vel_safe` the graph carries plain `geometry_msgs/msg/Twist`, because the muxer is
parameterised with `twist_mux.ros__parameters.use_stamped: false` and nav2's controller sits at its default
`controller_server.ros__parameters.enable_stamped_cmd_vel`, which is not set anywhere in this tree. The muxer
subscribes each entry under `topics:` on its own, so a disagreement between those two settings is **per
input**, and how it looks from this node depends on which input went silent. Move the muxer half and every
input mismatches: nothing arrives on `/cmd_vel`, `cmd_vel_timout` expires, and this node does exactly what it
is designed to do — publish a zeroed `cmd_vel_safe` — so the node list and the topic both look alive over a
dead drive path. Move only the controller half and `/cmd_vel` goes on carrying the entries that still match —
measured: the supervisor's `logic` entry, the highest-priority one, kept arriving — so this node never sees a
timeout and cannot tell that the planner has stopped being heard. The coupling, with its evidence, is on
[the parameter-surface page](../open_mower/params/README.md).

`mower_comms` re-publishes the winning twist as `cmd_vel_safe` **unless** one of these holds
([`mower_comms.cpp:238-254`](src/mower_comms.cpp#L238)):

| condition | effect | line |
|---|---|---|
| any emergency (high-level bits **or** low-level bitmask) | linear and angular forced to 0, mower duty zeroed | `:238-243` |
| no `cmd_vel` for more than `cmd_vel_timout` (default **1.0 s**) | twist forced to 0 | `:244-248`, default at `:1192` |
| no `cmd_vel` for more than **25 s** | twist 0 **and** mower duty zeroed | `:249-254` |

The wheel controllers subscribe to `cmd_vel_safe` and to nothing else:
[`_odrive_can4x4.launch:14-15`](../open_mower/launch/include/_odrive_can4x4.launch#L14) and
[`_hoverboard4x4.launch:8,14`](../open_mower/launch/include/_hoverboard4x4.launch#L8). **Renaming
`cmd_vel_safe` does not produce an error — it produces a robot that receives commands and never moves.**

While the commanded twist is zero for ≥ 10 s, the node also resets the velocity integrators on all wheels
([`:261-286`](src/mower_comms.cpp#L261)) — a deliberate anti-windup behaviour, not a bug.

## Published topics

| topic | type | advertised at | who consumes it |
|---|---|---|---|
| `mower/status` | `mower_msgs/Status` | `:1224` | `monitoring` ([`monitoring.cpp:316`](../mower_logic/src/monitoring/monitoring.cpp#L316)) → the MQTT `robot_state` payload |
| `mower/uss` | `sensor_msgs/Range` × `USS_COUNT` | `:1225` | `range_sensor_layer`, but only in the **standalone** ultrasonic costmap — **ROS 1:** [`uss_costmap_params.yaml:40`](../open_mower/params/uss_costmap_params.yaml#L40), **ROS 2 product:** [`nav2_uss_costmap.yaml`](../open_mower/params/nav2_uss_costmap.yaml) (`uss_layer.topics: ["/mower/uss"]`) — and it is **not** a plugin of the navigation costmaps in either graph: commented out of the ROS 1 ones ([`costmap_common_params.yaml:16`](../open_mower/params/costmap_common_params.yaml#L16)), absent from the ROS 2 lists (`nav2_local_costmap.yaml` names `static_layer` + `contact_layer`, `nav2_global_costmap.yaml` names `static_layer` only) |
| `mower/bumper` | `contact_sensor_layer/Contact` × `CONTACT_COUNT` | `:1226` | `contact_sensor_layer` in the **local** costmap only ([`local_costmap_params.yaml:25`](../open_mower/params/local_costmap_params.yaml#L25)); it is **commented out** of the global one ([`global_costmap_params.yaml:14`](../open_mower/params/global_costmap_params.yaml#L14)), so the `contact_layer:` block in [`costmap_common_params.yaml:26`](../open_mower/params/costmap_common_params.yaml#L26) — loaded into **both** namespaces at [`_move_base.launch:14-15`](../open_mower/launch/include/_move_base.launch#L14) — is read by nothing in the global costmap. Subscription at [`contact_sensor_layer.cpp:85`](../lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp#L85). The frame-name contract — and a mismatch with the STRIGA urdf — is stated once on the [`contact_sensor_layer` page](../lib/navigation_layers/contact_sensor_layer/README.md) |
| `imu/data_raw` | `sensor_msgs/Imu` | `:1228` | `robot_localization` via the `~imu_in` remap in [`_localization.launch:3`](../open_mower/launch/include/_localization.launch#L3) |
| `imu/mag` | `sensor_msgs/MagneticField` | `:1230` | `mag_calibration`; **only advertised when `publish_mag` is true** (default false, `:1196`) |
| `cmd_vel_safe` | `geometry_msgs/Twist` | `:1232` | the wheel controllers — see the velocity path above |
| `mower/measured_vel` | `geometry_msgs/TwistStamped` | `:1233` | `antislip` (`twist_in`) and `uss_slowdown_costmap` (`measured_vel_topic`); built from wheel ticks at [`:497-572`](src/mower_comms.cpp#L497) |

None of these are latched.

## Subscribed topics

| topic | why | line |
|---|---|---|
| `cmd_vel` | the muxed command; stored with a timestamp, applied on the 50 ms timer | `:1237`, handler [`:808-813`](src/mower_comms.cpp#L808) |
| `/mower_logic/current_state` | forwarded to the sensorboard as `PACKET_ID_LL_HIGH_LEVEL_STATE` | `:1238`, handler [`:799-806`](src/mower_comms.cpp#L799) |
| `/odrive_driver/controller_status`, `/odrive_driver/odrive_status` | wheel ESC state, when `drive_type=odrive` | [`ODriveDrive.hpp:15-23`](src/ODriveDrive.hpp#L15) |
| `/front/hoverboard_driver/state`, `/rear/hoverboard_driver/state` | wheel ESC state, when `drive_type=hoverboard` | [`HoverboardDrive.hpp:18-26`](src/HoverboardDrive.hpp#L18) |

**The latched-topic hazard, answered for this package.** `mower_comms` contains **no MQTT code at all** —
no Paho, no broker connection, no topic strings (searched: `src/mower_comms/src/`). The retained-message
problem described in the MQTT contract page does not reach it directly. What *does* reach it is the ROS
analogue of the same hazard: `/mower_logic/current_state` is published **latched**
([`mower_logic.cpp:991`](../mower_logic/src/mower_logic/mower_logic.cpp#L991),
`advertise(…, 100, true)`), so a `mower_comms` that starts after `mower_logic` receives the last state
immediately and forwards it to the sensorboard without waiting for a live transition. Same class of bug as
a retained MQTT message: an arrival is not evidence of current activity.

## Services

| service | direction | line |
|---|---|---|
| `mower_service/mow_enabled` | provided; called by `mower_logic` ([`mower_logic.cpp:1003`](../mower_logic/src/mower_logic/mower_logic.cpp#L1003)) | `:1235`, handler [`:740-754`](src/mower_comms.cpp#L740) |
| `mower_service/emergency` | provided; called by `mower_logic` ([`mower_logic.cpp:1004`](../mower_logic/src/mower_logic/mower_logic.cpp#L1004)) | `:1236`, handler [`:756-797`](src/mower_comms.cpp#L756) |
| `mower_service/high_level_control` | **client created and never used** | created `:1166`; the only caller is the commented-out UI-event handler [`:828-867`](src/mower_comms.cpp#L828) |

`setEmergencyMode` semantics worth knowing: a **zero** `duration` means *infinite* — the bit stays set until
something clears it ([`:778-779`](src/mower_comms.cpp#L778)) — and an existing infinite bit is **not**
overwritten by a timed request ([`:769-773`](src/mower_comms.cpp#L769)). Bits with an expiry auto-reset on
the 50 ms timer ([`:196-205`](src/mower_comms.cpp#L196)). A kill-switch press (a 1→0 edge in the board's
`emergency_bitmask` at the bits marked `S`) clears **all** high-level bits
([`:218-229`](src/mower_comms.cpp#L218)).

## The configuration loop — the reason this page is contract tier

One server, three clients, and this package is the client that **writes back**.

```
mower_logic  ── dynamic_reconfigure server "/mower_logic" (MowerLogicConfig, 61 params)
     ▲  callback reconfigCB (:1052)                    ▲ setConfiguration (:976)
     │                                                │
  mower_comms ─── reads (:1169) ── mirrors (:1055) ────┘
     │
     └── serial config protocol ──→ sensorboard EEPROM
```

**Downward (ROS → board).** Every time the `mower_logic` config changes, `reconfigCB`
([`:1052-1154`](src/mower_comms.cpp#L1052)) does all of the following, unconditionally:

1. copies the whole config into a local mirror (`:1055`);
2. schedules **17 battery/charge parameters** to the board — `:1061-1081`, addresses in
   [`ll_datatypes.h:184-203`](src/ll_datatypes.h#L184);
3. parses `emergency_input_config` as a mini-DSL and schedules `CONTACT_ACTIVE_LOW` / `CONTACT_MODE` /
   `CONTACT_TIMEOUT` per contact index (`:1087-1130`). The grammar is one token per contact, comma
   separated: `!` active-low, `I` off, `M` monitor, `H` monitor + high-level latch, `E` low-level e-stop,
   `S` low-level e-stop + kill-switch marker, digits = timeout;
4. parses `uss_input_config` (`E` = active) and schedules `USS_ACTIVE` per index (`:1132-1147`);
5. schedules `COMMAND = CONFIGURATION_SAVE` (`:1149`, enum at
   [`ll_datatypes.h:174-177`](src/ll_datatypes.h#L174)) — i.e. **writes the board's flash**.

Consequence nobody states out loud: a reconfigure event for *any* parameter — even one this package ignores
— re-pushes all 17 values, the whole contact/USS configuration, and a flash-save command over a 115200 baud
serial line. That is the current behaviour, not a bug I fixed here, but it bounds how often the config
should be written from the app or the web UI.

**Upward (board → ROS).** Config responses are collected by `configTracker`
([`:612-726`](src/mower_comms.cpp#L612)) and, once the queue drains, `handleLowLevelConfig`
([`:897-981`](src/mower_comms.cpp#L897)) maps **17 addresses back onto `mower_logic` parameters**
([`:912-962`](src/mower_comms.cpp#L912)) — `charge_start_soc`, `charge_start_voltage`, `charge_stop_soc`,
`charge_stop_voltage`, `charge_stop_current`, `charge_max_current`, `charger_max_voltage`,
`charger_min_voltage`, `charge_min_battery_temperature`, `charge_max_battery_temperature`,
`charge_stop_balancer_temperature`, `battery_empty_voltage`, `battery_full_voltage`, `battery_low_soc`,
`battery_low_voltage`, `battery_shutdown_soc`, `battery_shutdown_voltage` — and then, if any changed:

```cpp
if(dirty) reconfigClient->setConfiguration(mower_logic_config);   // :976
```

That call sends the **entire 61-parameter blob**, not the 17 that changed. The contact and USS groups are
deliberately *not* mapped back (commented at [`:963-970`](src/mower_comms.cpp#L963)); anything else warns
([`:971`](src/mower_comms.cpp#L971)).

**What a second writer does.** Because `:976` writes the whole mirror, any change made elsewhere between
the callback at `:1055` and the write at `:976` is **overwritten with the stale value**. Today's arbitration
is "last whole-blob writer wins", with no audit trail. The tracker also assumes in-order responses: an
unexpected address aborts the queue match with an error ([`:702`](src/mower_comms.cpp#L702)) and it retries
up to 5 times per entry ([`:630`](src/mower_comms.cpp#L630), [`:710-725`](src/mower_comms.cpp#L710)).

**Why this is the migration's biggest gap.** `dynamic_reconfigure` does not exist in ROS 2 at all — no
release for any distro, upstream archived. There is no typed config blob to set, so `:976` has no target.
A naive translation to individually-named parameters silently changes the conflict rule from
*last whole blob wins* to *last individual parameter wins*, and nothing in this repository tests the config
path. The redesign (who may write each of the 61, and who wins) is an owner decision, not an implementation
detail — see the migration plan §4 and board task `M3.0`.

## Parameter surface (`~` private namespace)

| parameter | default | required? | read at |
|---|---|---|---|
| `ll_serial_port` | — | **required**, node exits without it | `:1172` |
| `wheel_radius_m` | — | **required** | `:1177` |
| `wheel_separation_m` | — | **required** | `:1182` |
| `mower_esc_enabled` | — | **required** | `:1187` |
| `cmd_vel_timout` *(sic — the name has a typo in the code)* | `1.0` | optional | `:1192` |
| `publish_mag` | `false` | optional | `:1196` |
| `drive_type` | `"odrive"` | optional | `:1201` |
| `imu_accel_axes`, `imu_gyro_axes` | — | **required**, format `"+x-y-z"` | `:1203`, `:1207`, parser [`:1022-1050`](src/mower_comms.cpp#L1022) |
| `mower_xesc/xesc_type` | — | only used when `mower_esc_enabled` is true | [`:1218-1222`](src/mower_comms.cpp#L1218) |

`ll_serial_port`, `wheel_radius_m`, `wheel_separation_m` and `mower_esc_enabled` are supplied by
[`_comms.launch:9-16`](../open_mower/launch/include/_comms.launch#L9) from
`params/hardware_specific/$(OM_BODY)/comms_params.yaml` (or an out-of-tree file when `OM_EXT_COMMS_PARAMS`
is set) plus `OM_WHEEL_RADIUS_M`, `OM_WHEEL_SEPARATION_M`, `OM_ENABLE_MOWER`.

`antislip` reads: `integration_time` 2.0, `absolute_angular_difference` 0.45, `slip_ratio_threshold` 0.95,
`wheel_noise_angular_threshold` 0.1, `antislip_vel` 0.3, `angular_antislip_timeout` 1.0
([`antislip.cpp:158-176`](src/antislip.cpp#L158)). `uss_slowdown_costmap` reads 19 parameters with defaults
at [`uss_slowdown_costmap.cpp:382-420`](src/uss_slowdown_costmap.cpp#L382); the launch overrides
`ttc_threshold` to 0.8 and `stop_distance` to 0.15
([`_comms.launch:29-31`](../open_mower/launch/include/_comms.launch#L29)).

## Serial protocol to the sensorboard

One port, **115200 baud** ([`:57`](src/mower_comms.cpp#L57)), packets COBS-encoded and terminated by a `0`
byte, CRC-CCITT over the payload ([`:1311-1381`](src/mower_comms.cpp#L1311)). Packet ids and the packed
structs are in [`ll_datatypes.h:24-32`](src/ll_datatypes.h#L24): `STATUS` 1, `IMU` 2, config `GET` 0x10 /
`SET` 0x11 / `ERR` 0x12, `HEARTBEAT` 0x42, `HIGH_LEVEL_STATE` 0x43, `MOTOR_STATE` 0x44. The heartbeat
carries the high-level emergency bitmask and the power requests
([`:288-295`](src/mower_comms.cpp#L288)) and is sent on every 50 ms timer tick
([`:1239`](src/mower_comms.cpp#L1239)) — **the serial link is the watchdog**; if this node stops, the board
stops hearing from it.

On every successful connect the node requests four diagnostics reads — restart reason, uptime, firmware
build and version ([`:1287-1292`](src/mower_comms.cpp#L1287)) — and a 10 s timer re-reads uptime to detect a
sensorboard restart ([`:735-738`](src/mower_comms.cpp#L735), detection at
[` :674-686`](src/mower_comms.cpp#L674)). After opening the port it sleeps **5 s** for the board to boot
before sending anything ([`:1266-1282`](src/mower_comms.cpp#L1266)).

## Hardware dependencies, and what runs in simulation

- **Serial device** for the sensorboard (`ll_serial_port`). The `serial` library is a hard dependency
  ([`package.xml:17`](package.xml#L17)) and is **not ported to ROS 2 at all**.
- **Wheel drive backend**, chosen by `drive_type`: `odrive` → [`ODriveDrive.hpp`](src/ODriveDrive.hpp)
  (subscribes to `odrive_ros_control` output, calls the `odrive_driver/sdo` service at
  [`ODriveDrive.hpp:23`](src/ODriveDrive.hpp#L23)); `hoverboard` →
  [`HoverboardDrive.hpp`](src/HoverboardDrive.hpp). Which ESC stack actually starts is chosen one level up,
  by `OM_DRIVE_ESC_TYPE` → `_$(OM_DRIVE_ESC_TYPE).launch`
  ([`_comms.launch:46`](../open_mower/launch/include/_comms.launch#L46)); the shipped value is
  `odrive_can4x4` (`striga-container/striga.env:92`), and the only two options in the tree are
  `_odrive_can4x4.launch` and `_hoverboard4x4.launch`.
- **Mower ESC** through `xesc_driver` ([`:1218-1222`](src/mower_comms.cpp#L1218)), only when
  `mower_esc_enabled` is true.

**Does it run in simulation? No — it is replaced.** With `OM_HW_SIMULATION=True` the launch starts
`mower_simulation/mower_comms_sim` **under the node name `mower_comms`**
([`_comms_sim.launch:8`](../open_mower/launch/include/_comms_sim.launch#L8)), which advertises the same
surface — `mower/status`, `mower/uss`, `mower/bumper`, `imu/data_raw`, `cmd_vel_safe`,
`mower/measured_vel` and both services ([`mower_comms_sim.cpp:400-411`](../mower_simulation/src/mower_comms_sim.cpp#L400)).
The sim is a drop-in at the node-name and topic level, which is exactly why the surface above must not
drift: the sim is the only thing QA can run without hardware.

## Change hazards

1. **`cmd_vel_safe` is not negotiable.** The drives subscribe to it by remap; nothing errors if it moves.
2. **The 17 mapped config addresses are a wire contract with firmware.** Renaming a `mower_logic` parameter
   breaks the mapping at [`:912-962`](src/mower_comms.cpp#L912) *and* the push at
   [`:1061-1081`](src/mower_comms.cpp#L1061) — silently, because the switch has a `default:` that only
   warns.
3. **`header.seq` has no ROS 2 target.** Four uses: [`:999`](src/mower_comms.cpp#L999) and
   [`:1012`](src/mower_comms.cpp#L1012) (`seq++` for IMU and magnetometer), and
   [`:1159`](src/mower_comms.cpp#L1159), [`:1160`](src/mower_comms.cpp#L1160) (initialised to 0 in `main`).
   A ROS 2 `std_msgs/Header` has no `seq` field, so this code has nowhere to go — it must be deleted or
   replaced with something else, not translated.
4. **Undeclared build dependency on `mower_logic`.** The code includes `mower_logic/MowerLogicConfig.h`
   ([`:45`](src/mower_comms.cpp#L45), [`:55`](src/mower_comms.cpp#L55)) but `mower_logic` appears in
   **neither** [`CMakeLists.txt`](CMakeLists.txt) `find_package` list nor
   [`package.xml`](package.xml). It builds only because the catkin superbuild puts every workspace
   package's generated headers on the include path. `dynamic_reconfigure` is the same story in reverse: it
   is in `find_package` ([`CMakeLists.txt:11`](CMakeLists.txt#L11)) but absent from `package.xml`.
   Building this package on its own (`--only-pkg-with-deps`) will fail.
5. **`drive_type=hoverboard` kills the node at startup.** [`:1242-1249`](src/mower_comms.cpp#L1242) reads:

   ```cpp
   if (drive_type == "hoverboard") { … } if(drive_type == "odrive") { … } else { FATAL; return 1; }
   ```

   The second `if` is not an `else if`, so `"hoverboard"` falls into the `else` and exits with
   `Unknown drive_type: hoverboard`. It is latent today only because **nothing in the tree sets
   `drive_type`** — the default `"odrive"` (`:1201`) is always used. Do not "fix" it by setting the value;
   fix the `if` first.
6. **The documented choose-one switch for the ultrasonic nodes does not exist.** The comment at
   [`_comms.launch:25-27`](../open_mower/launch/include/_comms.launch#L25) says
   `uss_slowdown_use_costmap=true → new node (default) / false → old raw-range node`, and the commented-out
   node at [`:33`](../open_mower/launch/include/_comms.launch#L33) uses
   `unless="$(arg uss_slowdown_use_costmap, default=true)"`. But **no `<arg>` with that name is declared
   anywhere in the file or the repository** (searched), and `$(arg name, default=true)` is not a valid
   roslaunch substitution form. So switching between the two nodes today means editing the launch file, and
   uncommenting that node as-is will fail at launch time, not fall back.
7. **`HOVERBOARD_ODOM` is off.** The define is commented out
   ([`:20`](src/mower_comms.cpp#L20)), so the two odom subscribers at
   [`:1255-1260`](src/mower_comms.cpp#L1255) and their handlers do not exist in the built binary.

## Open questions

- Is the whole-blob write-back at `:976` load-bearing, or would writing only the 17 changed parameters be
  acceptable? This decides how much of the ROS 2 redesign is mechanical.
- Should a config change really imply a flash save (`CONFIGURATION_SAVE`, `:1149`) every time? On a Pi
  writing config from the app repeatedly, board EEPROM wear is a real question.
- `highLevelClient` (`:1166`) is created and never used — is the physical UI button path coming back, or
  should the client and the commented handler at [`:828-867`](src/mower_comms.cpp#L828) be deleted?
- `antislip` calls `ros::init(…, "slip_detector")` ([`antislip.cpp:148`](src/antislip.cpp#L148)) while the
  launch names the node `antislip` ([`_comms.launch:19`](../open_mower/launch/include/_comms.launch#L19)).
  Harmless, but it means the graph name and the binary's own name disagree.
- Is `uss_slowdown` (the raw-range node) still wanted, or is it dead weight kept only as a rollback?
