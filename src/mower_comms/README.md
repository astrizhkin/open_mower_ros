# mower_comms

**TIER: contract.** This package owns the boundary between ROS and the low-level boards, and it owns the
one bidirectional configuration loop in the system. Everything below was read from the files linked; line
numbers are from `HW_0.1.X_ROS2` **except where marked [H5]** — the ROS 2 port (branch `task/H5-mower-comms`,
port commit `52a0bc4`) kept the C++ structure line-for-line where possible, but it did move lines: the
ROS 1 line anchors below still describe the ROS 1 base, which is the tree this page was written against.
Where the port *changed the fact*, the section itself was rewritten (configuration loop, parameter
surface, serial dependency, simulation) rather than leaving a ROS 1 sentence with an H5 footnote.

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
| `mower_comms` | [`CMakeLists.txt:171`](CMakeLists.txt#L171) | **yes** — [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) | the bridge described here |
| `antislip` | [`CMakeLists.txt:179`](CMakeLists.txt#L179) | **yes** — [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) | slip detector; publishes a capped twist on `/antislip_vel` |
| `uss_slowdown_costmap` | [`CMakeLists.txt:191`](CMakeLists.txt#L191) | **yes** — [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) | time-to-collision slowdown from the fused ultrasonic costmap |
| `uss_slowdown` | **not built on this branch — the target does not exist here.** The `add_executable(uss_slowdown …)` line of the ROS 1 base ([`CMakeLists.txt:185`](CMakeLists.txt#L185) in the base) was **withheld at its old position** on port: [the comment at `CMakeLists.txt:97-99`](CMakeLists.txt#L97) carries the reason (H5 brief §0.2: not ported by H5; a ported copy would double-drive `/uss_vel` with the costmap node); the source file stays on disk **unedited and uncompiled** | **no** — even in the base it was commented out at [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) | the older raw-range version; kept as the choose-one alternative, deferred at the target like `odrive_ros_control`'s sibling node is deferred in its launch file — the build-set signal is the table row, not only the CMake comment |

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
| `mower/bumper` | `contact_sensor_layer/Contact` × `CONTACT_COUNT` | `:1226` | `contact_sensor_layer` in the **local** costmap only ([`local_costmap_params.yaml:25`](../open_mower/params/local_costmap_params.yaml#L25)); it is **commented out** of the global one ([`global_costmap_params.yaml:14`](../open_mower/params/global_costmap_params.yaml#L14)), so the `contact_layer:` block in [`costmap_common_params.yaml:26`](../open_mower/params/costmap_common_params.yaml#L26) — loaded into **both** namespaces at [`_move_base.launch.py`](../open_mower/launch/include/_move_base.launch.py) — is read by nothing in the global costmap. Subscription at [`contact_sensor_layer.cpp:85`](../lib/navigation_layers/contact_sensor_layer/src/contact_sensor_layer.cpp#L85). The frame-name contract — and a mismatch with the STRIGA urdf — is stated once on the [`contact_sensor_layer` page](../lib/navigation_layers/contact_sensor_layer/README.md) |
| `imu/data_raw` | `sensor_msgs/Imu` | `:1228` | `robot_localization` via the `~imu_in` remap in [`_localization.launch.py`](../open_mower/launch/include/_localization.launch.py) |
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

**[H5] This section describes the ROS 2 port as shipped on `task/H5-mower-comms`; the ROS 1 shape it
replaced is kept below as the *why*, because the port preserved the behaviour, not the plumbing.**

`dynamic_reconfigure` does not exist in ROS 2 (no release, upstream archived), so the loop runs on the
**parameter plane** — per the coordinator's ruling A. The contract as implemented:

- The node keeps a **client to `/mower_logic`'s parameters** (`rclcpp::AsyncParametersClient`). The 61
  config names are fetched as **one startup batch** (`get_parameters(names)`), then kept fresh by two
  paths: a filtered `/parameter_events` subscription (`event.node == "/mower_logic"` ∩ the 61 names —
  any change triggers an async re-fetch; the store is the source of truth, event payloads can be
  partial), and a 5 s wall timer retry while the fetch has not completed. **There is no `on-set`
  callback on this node and none was ported:** `add_on_set_parameters_callback` is server-side
  machinery — in this tree it is registered by `/mower_logic` itself and, in the gate suite, by the
  stand-in `/mower_logic` stub; the client's only push signal is the events subscription.
- **Downward (params → board):** a completed fetch runs the same `reconfigCB` body as ROS 1 — mirror the
  whole config, schedule the 17 battery/charge parameters, parse `emergency_input_config` /
  `uss_input_config`, and schedule `CONFIGURATION_SAVE` (flash). The *unconditional-on-any-change* shape
  is preserved deliberately (same serial traffic, same EEPROM question).
- **Upward (board → params):** `configTracker` → `handleLowLevelConfig` maps the same 17 addresses onto
  the same 17 names and writes back **only if dirty**, via `writeConfigToLogic()` (:713): **one
  batched** `set_parameters` call carrying the changed names, whose **per-name results** are inspected
  (there is no whole-blob `setConfiguration` in ROS 2 — the per-name verdicts arrive in the result
  vector). The arbitration rule
  therefore changed **in kind**, under the ruling: from *last whole-blob writer wins* to **per-name last
  write wins**, with the refusal path visible — a name refused by `/mower_logic`'s on-set callback is
  logged per name (`write-back refused by /mower_logic: '<name>': …`), which the ROS 1 blob write could
  not report (measured in the gate suite: 61 refusal lines when a stub refuses at the source, raw/46).
- Two measured Jazzy facts the implementation carries: a batch `get_parameters` containing **any**
  NOT_SET name delivers an **empty** vector to the callback (raw/42), and — server-side, on whoever
  registers it (the stub in the gate suite; `mower_comms` itself registers none) — the handle returned
  by `add_on_set_parameters_callback` must be kept alive, because a discarded handle silently
  deregisters the callback (raw/45). Both are pinned in the gate suite.

**The ROS 1 shape (why the section was written the way it was):** one dynamic_reconfigure server, three
clients, this package the one that writes back; `reconfigCB` (:1052) mirrored the whole blob, `:976`
wrote the whole blob back. Everything that paragraph warned about — whole-blob arbitration, flash-save
per change, the 17-address wire contract — still holds; only the transport changed.

## Parameter surface (node parameters)

**[H5] The ROS 1 `~` private-namespace list below is superseded: the names are unchanged (including the
`cmd_vel_timout` typo — it is a wire name) but they are node parameters now, declared by the node, with
the H4 rule applied — every parameter the node reads is declared at the type it reads, and the four
required ones keep the refusal shape (empty string / missing → node refuses to start, same fatal as
ROS 1).**

| parameter | default | required? | ROS 1 read | [H5] notes |
|---|---|---|---|---|
| `ll_serial_port` | — | **required**, node exits without it | `:1172` | the hw-comm seam opens THIS path (`ProxySerial`) — see Hardware below |
| `wheel_radius_m` | — | **required** | `:1177` | |
| `wheel_separation_m` | — | **required** | `:1182` | |
| `mower_esc_enabled` | — | **required** | `:1187` | also gates the blade facade |
| `cmd_vel_timout` *(sic — the name has a typo in the code)* | `1.0` | optional | `:1192` | |
| `publish_mag` | `false` | optional | `:1196` | |
| `drive_type` | `"odrive"` | optional | `:1201` | the if/if-else fatal shape is PRESERVED, not fixed (hazard 5) |
| `imu_accel_axes`, `imu_gyro_axes` | — | **required**, format `"+x-y-z"` | `:1022-1050` | refusal on unparseable |
| `mower_xesc.xesc_type` (+ `serial_port`, `motor_pole_pairs`, `has_motor_temp`, `min_motor_rpm_critical`, `min_motor_rpm`, `max_motor_rpm`) | — | only used when `mower_esc_enabled` is true | `:1218-1222` | [H5] dotted names under the `mower_xesc.` prefix, declare-if-unset with a NOT_SET default; the blade values are copied to the flat leaf names the H2 façade (`xesc_driver::XescDriver` → `vesc_driver::VescDriver`) reads — the façade declares-if-unset on its side too, and the `~/mower_xesc` sub-handle of ROS 1 is what the dotted prefix re-derives |
| `hwcomm_publish` | `false` | optional | — (new, seam) | **the hw-comm tap**: true ⇒ every byte read/written on the serial port is published on `hwcomm_topic` (default `/hwcomm/serial_traffic`, type `hwcomm_msgs/msg/SerialTraffic`). OFF is byte-identical to a tap-less binary; the pair gate for THIS port is H5 G7 (drift 0 both states + two red controls, acceptance/H5/raw/98) |
| `hwcomm_topic` | `/hwcomm/serial_traffic` | optional | — (new, seam) | only honoured when `hwcomm_publish` is true |

`ll_serial_port`, `wheel_radius_m`, `wheel_separation_m` and `mower_esc_enabled` are supplied by
[`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) from the parameter file its
`PARAMS_PATH` + `OM_EXT_COMMS_PARAMS` contract names — with `OM_EXT_COMMS_PARAMS` unset it falls back
to this repository's `params/hardware_specific/STRIGA/comms_params.yaml` — plus the `OM_*` env
overrides, and the `mower_xesc.*` values live in whichever file that resolves to — the ROS 1
`$(find open_mower)/params/hardware_specific/`
per-body layout collapsed with the deploy rework (task-65 chain).

`antislip` reads: `integration_time` 2.0, `absolute_angular_difference` 0.45, `slip_ratio_threshold` 0.95,
`wheel_noise_angular_threshold` 0.1, `antislip_vel` 0.3, `angular_antislip_timeout` 1.0, plus the
`imu_in`/`twist_in` remapped input names — all declared by the node at the type it reads
([antislip.cpp](src/antislip.cpp)). `uss_slowdown_costmap` declares its 18 parameters with the same
defaults as ROS 1; launch overrides `ttc_threshold` to 0.8 and `stop_distance` to 0.15.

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

- **Serial device** for the sensorboard (`ll_serial_port`). **[H5]** The `serial` library is **vendored**
  at [`src/lib/serial`](../lib/serial) — six frozen upstream files (bytes AND git modes are a branch
  gate: the runner's vendored-serial blob check) — and the node no longer opens it directly: the link
  runs through the **`hwcomm_proxy::ProxySerial` seam** (frozen contract, `ISerialPort`:
  setPort/setBaudrate/setTimeout/open/close/isOpen/available/read/write). `hwcomm_publish: true` mirrors
  every byte pair onto `hwcomm_topic`; the device path stays the node's parameter
  (`/dev/ttyAMA1` in production) — the tap, not the port, is the new thing. A missing device is survivable:
  the 5 s retry loop and the `allow_send` gating mean the node never exits on an absent board (H5 G8).
- **Wheel drive backend**, chosen by `drive_type`: `odrive` → [`ODriveDrive.hpp`](src/ODriveDrive.hpp)
  (subscribes to `odrive_ros_control` output, calls the `odrive_driver/sdo` service at
  [`ODriveDrive.hpp:23`](src/ODriveDrive.hpp#L23)); `hoverboard` →
  [`HoverboardDrive.hpp`](src/HoverboardDrive.hpp). Which ESC stack actually starts is chosen one level up,
  by `OM_DRIVE_ESC_TYPE` → `_$(OM_DRIVE_ESC_TYPE).launch`
  ([`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py)); the shipped value is
  `odrive_can4x4`, and the only two options in the tree are `_odrive_can4x4.launch.py` and
  `_hoverboard4x4.launch.py` — the hoverboard one starts on this branch only as the msgs-only carve-out
  (driver deferred at the target, §0.4 of the H5 brief).
- **Mower ESC** through `xesc_driver` ([`:1218-1222`](src/mower_comms.cpp#L1218)), only when
  `mower_esc_enabled` is true. **[H5]** the façade is the H2-ported `xesc_driver::XescDriver` →
  `vesc_driver::VescDriver` (xesc_mini), and its serial tap already exists from H2 — H5 adds no site
  there. The blade pairing (handshake → SET_DUTY on the wire → `/mower/status` blade fields) is proven
  by the G5 leg of the pty gate suite.

**Does it run in simulation? [H5] The real node now does — and the sim still replaces it by default.**
After the port, `mower_comms` starts with no hardware at all: the serial link sits in its reconnect/silence
loop, the graph surface (`mower/status`, `mower/uss`, `mower/bumper`, `imu/data_raw`, `cmd_vel_safe`,
`mower/measured_vel`, all three services) is live, and the wire census profile agrees with it byte-exactly
in both tap states (raw/98). With `OM_HW_SIMULATION=True` the launch still starts
`mower_simulation/mower_comms_sim` **under the node name `mower_comms`** — the sim remains the scripted
fake-board option; the ported node is the real binary replaying a fake board, and that difference matters
for what a test can prove: see "How to test without hardware" below. The sim's drop-in surface is still
why the topic list above must not drift.

## How to test without hardware

Everything below runs in the dev image against the branch; no gate here needs a board.

- **Authored wire fixtures** — [`test/data/`](test/data) holds seven `uartlog/v1` LL sessions
  (nominal, board_silence, emergency variants, blade pairing…) with a sha256 manifest; they are the
  wire oracle, authored against the ROS 1 protocol (not recorded from this port).
- **`comms_gates_pty_test`** (gtest, in `CMakeLists` under BUILD_TESTING) forks the **built binary** on a
  stdlib pty and replays a fixture FROM-record by record: cmd_vel_safe forwarding (G2 shape), emergency
  bits (G4), LL config request/response traffic (G3), and the G5 blade pairing against **H2's own
  committed VESC fixtures** on a second pty. Run standalone:
  `cd build/mower_comms && ./comms_gates_pty_test`.
- **Graph legs** — `team/tools/fixtures/h5_comms_graph.py` brings up mower_comms + antislip +
  uss_slowdown_costmap on a pty replay and runs a probe command at warm: hwcomm OFF/ON captures feed
  `tools/wire_census.py check --profile mower-comms` (G6/G7: drift 0 both states, red on the two crossed
  states); `hwcomm_publish: true` + a BEST_EFFORT subscriber gives the export-rate histogram (G1 Ⓥ).
- **Reconnect/silence** — the `board_silence` fixture leg: the 5 s loop keeps running, `allow_send`
  gates writes, the node never exits (G8).
- Full gate-by-gate evidence: `team/epic/epic-1-ros2/acceptance/H5/run.md` (+ `raw/`, failures included).

## Change hazards

1. **`cmd_vel_safe` is not negotiable.** The drives subscribe to it by remap; nothing errors if it moves.
2. **The 17 mapped config addresses are a wire contract with firmware.** Renaming a `mower_logic` parameter
   breaks the mapping at [`:912-962`](src/mower_comms.cpp#L912) *and* the push at
   [`:1061-1081`](src/mower_comms.cpp#L1061) — silently, because the switch has a `default:` that only
   warns.
3. **`header.seq` had no ROS 2 target — [H5] resolved by deletion.** Four uses at the base
   ([`:999`](src/mower_comms.cpp#L999), [`:1012`](src/mower_comms.cpp#L1012), [`:1159-1160`](src/mower_comms.cpp#L1159)).
   A ROS 2 `std_msgs/Header` has no `seq` field; the port deleted the counter and its increments
   (nothing in this tree consumes it — checked against the consumers of `imu/data_raw` and `imu/mag` —
   and per-message ordering is already carried by `stamp`).
4. **Undeclared build dependency on `mower_logic` — [H5] resolved, and it was a real blind spot.** The
   base built only because the catkin superbuild put every package's generated headers on the include
   path. Under ament that stops being true the moment a package *consumes* the header across a package
   boundary — H5 is that first consumer — so the port added `install + ament_export_include_directories`
   to `mower_logic` (commit `e961adf`, the §1 allow-list exception the lead ACK'd) and
   `find_package(mower_logic)` + `<depend>` here. The config types are the generated parameter-schema
   header (`mower_logic/MowerLogicConfig.h`), kept as the single source for the 61 names.
5. **`drive_type=hoverboard` kills the node at startup.** [`:1242-1249`](src/mower_comms.cpp#L1242) reads:

   ```cpp
   if (drive_type == "hoverboard") { … } if(drive_type == "odrive") { … } else { FATAL; return 1; }
   ```

   The second `if` is not an `else if`, so `"hoverboard"` falls into the `else` and exits with
   `Unknown drive_type: hoverboard`. It is latent today only because **nothing in the tree sets
   `drive_type`** — the default `"odrive"` (`:1201`) is always used. Do not "fix" it by setting the value;
   fix the `if` first.
6. **The documented choose-one switch for the ultrasonic nodes does not exist.** The comment at
   [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) says
   `uss_slowdown_use_costmap=true → new node (default) / false → old raw-range node`, and the commented-out
   node at [`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py) uses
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
- `antislip` names its node **`slip_detector`** at construction (`make_shared<rclcpp::Node>("slip_detector")`,
  [`antislip.cpp:161`](src/antislip.cpp#L161) — the ROS 1 `ros::init(…, "slip_detector")` at base :148,
  ported) while the launch names the
  launch names the node `antislip` ([`_comms.launch.py`](../open_mower/launch/include/_comms.launch.py)).
  Harmless, but it means the graph name and the binary's own name disagree.
- Is `uss_slowdown` (the raw-range node) still wanted, or is it dead weight kept only as a rollback?
