# e3_lib — the E3KV radio protocol

**TIER: contract.** This package defines the wire format between the robot and the base station / handheld
radio stack. Everything else in the tree that speaks E3 either links this header or duplicates it. Read it
before touching `xbot_monitoring`, `xbot_driver_gps`, or any behaviour that registers an action.

There is no upstream. The package is three things: a **header-only codec**
([`include/e3_lib/e3parser.h`](include/e3_lib/e3parser.h)), **one node**
([`src/radio_bridge_node.cpp`](src/radio_bridge_node.cpp)), and **one message + one service**
([`msg/E3KVInput.msg`](msg/E3KVInput.msg),
[`srv/ScheduleE3KV.srv`](srv/ScheduleE3KV.srv)). On the **ROS 1 line** the library target is a
stub — `add_library(e3_lib src/e3_lib_dummy.cpp)`, *"Header-only library — dummy source so
catkin can link it"* (that line cite is to the ROS 1 branch's CMakeLists) — yet exported as a
library, so consumers there link an empty archive. On **this (ROS 2) line** there is no library
archive and never will be: the package generates the two interfaces, installs the codec header,
and **since H6 (task-79, 2026-12-09) builds and installs the `radio_bridge_node` executable** —
the port, launched inside the split guard by
`_gps.launch.py` (graph and suite proofs: `team/epic/epic-1-ros2/acceptance/H6/`). The catkin
dummy stays unbuilt here deliberately (header-only needs no archive; CMakeLists.txt carries the
dated carve-out history).
[`package.xml:7`](package.xml#L7) declares MIT; **there is no `LICENSE` file in this package**.

## Three parties, one protocol

| party | package | owns |
|---|---|---|
| `radio_node` (node name `rtcm_serial_node`) | `xbot_driver_gps` | **the serial device**, framing, CRC on receive, RTCM, RSSI, the TX window |
| `radio_bridge` (node `radio_bridge_node`) | `e3_lib` | KV semantics: batching, immediate send, ACK, retransmit |
| `xbot_monitoring` | `xbot_monitoring` | what the keys **mean** — telemetry, action list, inbound dispatch |

They are wired together only by remaps in
[`_gps.launch:49-57`](../../open_mower/launch/include/_gps.launch#L49), inside a
`group if OM_RADIO_MODE == 'split'` ([`:32`](../../open_mower/launch/include/_gps.launch#L32)). In any other
radio mode **`radio_bridge` does not exist**, and `xbot_monitoring`'s service client then fails on every call —
`send_e3kv` logs a warning each time
([`xbot_monitoring.cpp:135-139`](../xbot_monitoring/src/xbot_monitoring.cpp#L135)).

## The frame

```
0xE3 | lenH lenL | senderH senderL | KV data (len bytes) | CRC-24 (3 bytes)
```
([`e3parser.h:112`](include/e3_lib/e3parser.h#L112),
[`build_e3_frame:130-147`](include/e3_lib/e3parser.h#L130)).

- **KV data is capped at `0x3FF` = 1023 bytes**; minimum frame 8 bytes
  ([`:53-54,72-73,113,131-132`](include/e3_lib/e3parser.h#L53)).
- **CRC-24Q**: polynomial `0x1864CFB`, init `0`, no reflection, no final xor
  ([`crc24q:25-35`](include/e3_lib/e3parser.h#L25)), computed over the **whole frame including preamble,
  length and sender id** ([`validate_e3_crc:37-45`](include/e3_lib/e3parser.h#L37)).
- `sender_id` is **not** a pairing mechanism — it is a 16-bit tag derived from the first four hex characters
  of `robot_id`, which `_gps.launch:33,41` feeds from `ROBOT_ID` (documented there as *"First chars of
  /etc/machine-id"*). An unset or unparseable `robot_id` falls back to `0x0001` with a warning
  ([`radio_node.cpp:454-469`](../xbot_driver_gps/src/radio_node.cpp#L454)). Two robots with the same first four
  characters of `machine-id` are indistinguishable on the wire. **Nothing filters on `sender_id`** — the
  robot accepts any E3 frame from any sender.

## The KV entry

Four bytes of header plus payload ([`append_kv_to_bytes:51-65`](include/e3_lib/e3parser.h#L51)):

| byte(s) | content |
|---|---|
| 0-1 | key, **big-endian** `uint16` |
| 2 | `meta` = `cmd_type` (2 bits, `<<6`) \| `data_unit` (3 bits, `<<3`) \| payload length high 3 bits |
| 3 | payload length low 8 bits |
| 4+ | payload |

- `cmd_type`: `SET=0, GET=1, ACK=2, NACK=3` ([`:10`](include/e3_lib/e3parser.h#L10)).
- `data_unit`: `BYTE=0 BOOL=1 INT16=2 INT32=3 FLOAT32=4 INT64=5 DOUBLE=6 CHAR=7`
  ([`:11`](include/e3_lib/e3parser.h#L11)); sizes in
  [`data_unit_bytes:173-185`](include/e3_lib/e3parser.h#L173).
- **Multi-byte payloads are little-endian.** The codec never says so — it treats payload as opaque bytes.
  The endianness is stated only in
  [`../xbot_monitoring/e3_keys.json`](../xbot_monitoring/e3_keys.json) (`enums.data_unit`, e.g. *"INT32 …
  little-endian"*) and is implied by the encoders in
  [`xbot_monitoring.cpp:171-247`](../xbot_monitoring/src/xbot_monitoring.cpp#L171).
- **The one exception is the action list**, whose payload is a sequence of big-endian `uint16` keys
  ([`xbot_monitoring.cpp:748-751`](../xbot_monitoring/src/xbot_monitoring.cpp#L748)) — and the spec file says
  so explicitly.
- **Nothing cross-checks `data_unit` against the payload length.** `data_unit_bytes` is called by nobody in
  the tree, and [`parse_e3_payload:92-109`](include/e3_lib/e3parser.h#L92) accepts any `plen`. A KV declaring
  `FLOAT32` with a 1-byte payload is parsed, forwarded, and retransmitted.
- A truncated entry is **kept, not rejected**: if `pos + 4 + plen` runs past the buffer, the entry is pushed
  with an empty payload and the cursor still advances
  ([`:103-106`](include/e3_lib/e3parser.h#L103)).

## The key space — two maps, and they disagree

The C++ helper names the ranges ([`key_range_name:163-171`](include/e3_lib/e3parser.h#L163)); the JSON spec
names them differently ([`e3_keys.json → key_ranges`](../xbot_monitoring/e3_keys.json)):

| range | `key_range_name()` (C++) | `e3_keys.json` | in use |
|---|---|---|---|
| `0x0000-0x00FF` | Error | Error | no keys defined |
| `0x0100-0x01FF` | State | State | `0x0100` ACTION_LIST |
| `0x0200-0x02FF` | Command | Command — *"Reserved for future command keys (ESPHome → ROS)"* | **no keys defined** |
| `0x0300-0x03FF` | **Sensor** | **Action** | 31 action keys |
| `0x0400-0x04FF` | Sensor | Sensor | 14 keys specified, **none sent by any code** |
| `0x0500-0x08FF` | Telemetry | Telemetry | `0x0800-0x0808` |
| `0x0900-0x09FF` | **FlowControl** | *(absent)* | **no key handled anywhere** |

The disagreement is not cosmetic: the bridge logs every batched key with `key_range_name`
([`radio_bridge_node.cpp:99-100`](src/radio_bridge_node.cpp#L99)), so **action keys are logged as
`range=Sensor`**. And `FlowControl` exists only in the C++ map — `0x0900` appears nowhere else in the tree.

### Keys actually assigned, and by whom

- **`0x0100` ACTION_LIST** — outbound, `SET/BYTE`, payload = the enabled action keys as big-endian pairs.
  Sent on every `registerActions` call
  ([`xbot_monitoring.cpp:737-759,796`](../xbot_monitoring/src/xbot_monitoring.cpp#L737)).
- **`0x0300-0x03E1` actions** — assigned by the behaviours themselves, one `createAction(..., e3_key)` per
  action: [`IdleBehavior.cpp:198-201`](../../mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp#L198)
  (`0x0300-0x0303`),
  [`ManualBehavior.cpp:99-103`](../../mower_logic/src/mower_logic/behaviors/ManualBehavior.cpp#L99)
  (`0x0320-0x0324`),
  [`AreaRecordingBehavior.cpp:504-515`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L504)
  (`0x0340-0x034B`),
  [`DockingBehavior.cpp:39`](../../mower_logic/src/mower_logic/behaviors/DockingBehavior.cpp#L39) (`0x0360`),
  [`UndockingBehavior.cpp:192`](../../mower_logic/src/mower_logic/behaviors/UndockingBehavior.cpp#L192)
  (`0x0380`), [`DebugBehavior.cpp:267`](../../mower_logic/src/mower_logic/behaviors/DebugBehavior.cpp#L267)
  (`0x03A0`),
  [`MowingBehavior.cpp:698-702`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L698)
  (`0x03C0-0x03C4`), and two in
  [`mower_logic.cpp:959,966`](../../mower_logic/src/mower_logic/mower_logic.cpp#L959) (`0x03E0`
  reset-emergency, `0x03E1` new-map). **31 keys in code; the spec file lists 30 — `0x03E1` is missing from
  `e3_keys.json`.**
- **`0x0400-0x0411` sensors** — 14 keys (voltages, battery SOC/current/temperature, ESC and mow-motor
  temperatures, mow RPM, GPS accuracy, RSSI, surface angle) defined **only** in the spec file. No code in this
  repository sends them.
- **`0x0800-0x0808` telemetry** — the nine keys `xbot_monitoring` actually sends, defined as `constexpr` in
  [`xbot_monitoring.cpp:144-154`](../xbot_monitoring/src/xbot_monitoring.cpp#L144) and packed in
  [`send_robot_state_telemetry:156-247`](../xbot_monitoring/src/xbot_monitoring.cpp#L156): position (3×float32),
  orientation (4×float32), battery %, GPS %, is-charging, **emergency bitmask** (`uint32`, high 16 bits =
  ROS high-level, low 16 = LL board — the two halves use **different** bit maps, documented in
  `e3_keys.json → emergency_bits`), action progress, current state (raw `uint8` from `HighLevelStatus.state`),
  current job (3×int16).

## The bridge node

All of its I/O is on the private namespace; the launch remaps three of the four names
([`_gps.launch:52-56`](../../open_mower/launch/include/_gps.launch#L52)):

| name | type | direction |
|---|---|---|
| `~/tx_e3_payload` | `std_msgs/UInt8MultiArray` (raw **KV bytes**, not a frame) | out → `radio_node` frames it |
| `~/rx_e3_payload` | `std_msgs/UInt8MultiArray` (raw KV bytes) | in ← `radio_node` stripped the frame |
| `~/rx_e3kv` | `e3_lib/E3KVInput` | in — one message per parsed KV |
| `~/schedule_e3kv` | `e3_lib/ScheduleE3KV` (`E3KVInput[] → bool,string`) | service, called by `xbot_monitoring` at the absolute name `/radio_bridge/schedule_e3kv` ([`xbot_monitoring.cpp:857`](../xbot_monitoring/src/xbot_monitoring.cpp#L857)) |

Parameters ([`radio_bridge_node.cpp:275-278`](src/radio_bridge_node.cpp#L275)) — none of them is set by any
shipped parameter file:

| parameter | default | effect |
|---|---|---|
| `batch_interval` | 20.0 s | how often the batch buffer is flushed (`:286`) |
| `retry_interval` | 5.0 s | retransmit period for un-acked immediate keys (`:287`) |
| `max_retries` | 6 | then `ROS_ERROR` and the key is dropped (`:150-153`) |
| `batch_max_entries` | 100 | buffer ceiling (`:106-113`) |

**Immediate vs batched is decided by one contiguous range**, not by the spec's per-range policy:
`is_immediate_key` is `0x0000-0x03FF` ([`:16-18`](src/radio_bridge_node.cpp#L16)). So Error, State, Command
and Action keys go out at once with ACK tracking; Sensor and Telemetry keys wait for the 20 s batch.
The spec marks **State as batched**, so `0x0100` ACTION_LIST is sent immediately — a single range cannot
express the spec's table.

- **Batching deduplicates by key**: the buffer is a `std::map<uint16_t, BufferedEntry>`
  ([`:41`](src/radio_bridge_node.cpp#L41)), so two updates to the same telemetry key inside 20 s collapse to
  the last one. That is intended for gauges and is wrong for anything countable.
- **The overflow path does not do what its log line says.** *"dropping oldest"*
  ([`:107`](src/radio_bridge_node.cpp#L107)) erases from the beginning of a **key-ordered** map
  ([`:109-112`](src/radio_bridge_node.cpp#L109)) — it drops the **lowest-numbered keys**, deterministically,
  not the stalest.
- **ACKs are generated for every inbound immediate-range key**, whether or not any subscriber wants it
  ([`:234-240`](src/radio_bridge_node.cpp#L234)); the ACK carries the same `data_unit` and an empty payload.
  Inbound `ACK`/`NACK` clear a pending entry, and an ACK for a key the bridge never sent logs a warning
  ([`:219-229`](src/radio_bridge_node.cpp#L219)).
- Retransmission re-sends the whole pending set together
  ([`:134-173`](src/radio_bridge_node.cpp#L134)); after `max_retries` the key is dropped with `ROS_ERROR`.
  **A dropped action command is unrecoverable from the robot's side** — the remote has no way to know except
  the absence of a state change.

## Who links `e3_lib`, and what of it is actually used

`xbot_monitoring` and `xbot_driver_gps` both declare the dependency. Measured call sites across the tree:

| function | callers |
|---|---|
| `parse_e3_payload` | 1 — the bridge ([`:211`](src/radio_bridge_node.cpp#L211)) |
| `split_into_payloads` | 3 — the bridge |
| `crc24q` | 1 — `radio_node` on **transmit** ([`radio_node.cpp:123`](../xbot_driver_gps/src/radio_node.cpp#L123)) |
| `key_range_name`, `cmd_type_name` | logging only |
| `validate_e3_crc`, `parse_e3_frame`, `parse_e3_frame_v2`, `build_e3_frame`, `build_e3_payload`, `data_unit_bytes` | **zero** |

So the library's own frame builders and frame parsers are dead code, and each consumer re-implements its
half:

- **TX framing is duplicated.** `radio_node`'s `enqueue_e3_frame`
  ([`radio_node.cpp:111-129`](../xbot_driver_gps/src/radio_node.cpp#L111)) builds the same bytes as
  `build_e3_frame`, and calls `e3::crc24q` itself.
- **RX validation lives elsewhere, and CRC-24Q is implemented twice.** `radio_node` feeds the port to
  `RTCMParser` ([`radio/rtcmparser.h:15-19`](../xbot_driver_gps/src/radio/rtcmparser.h#L15)), a
  preamble-driven state machine registered for `0xD3` (RTCM3) and `0xE3` (E3)
  ([`radio_node.cpp:447`](../xbot_driver_gps/src/radio_node.cpp#L447)), with its **own 256-entry CRC-24Q
  table** ([`rtcmparser.cpp:9`](../xbot_driver_gps/src/radio/rtcmparser.cpp#L9)) and its own compare-and-count
  ([`:194-205`](../xbot_driver_gps/src/radio/rtcmparser.cpp#L194)). `e3_lib::validate_e3_crc` is never called.
  The bridge therefore parses **without** checking a CRC — safe today only because `radio_node` already
  dropped bad frames. **Any other producer on `rx_e3_payload` would feed unvalidated bytes into the KV
  path.**
- `radio_node` also re-parses the frame header itself for the log line and the TX-window decision
  ([`radio_node.cpp:183-205`](../xbot_driver_gps/src/radio_node.cpp#L183)) instead of using
  `parse_e3_frame_v2`.

## Who owns the radio

**One process owns the port: `radio_node`.** It opens it in a dedicated RX thread with 1 s reconnect backoff
([`radio_node.cpp:227-275`](../xbot_driver_gps/src/radio_node.cpp#L227)); `serial_port` and `baudrate` are
required (`ROS_FATAL` and exit otherwise, [`:449-452`](../xbot_driver_gps/src/radio_node.cpp#L449)). Shipped
values are `/dev/ttyAMA0` @ 115200 with `rssi_poll_period: 5.0`
([`radio_params.yaml:1-4`](../../open_mower/params/hardware_specific/STRIGA/radio_params.yaml#L1));
`OM_RADIO_PORT` / `OM_RADIO_BAUDRATE` override them
([`_gps.launch:39-40`](../../open_mower/launch/include/_gps.launch#L39)).

Two ROS topics can cause a write, and **both are treated as E3 traffic**:

- `~/tx_e3_payload` — KV bytes, framed by the node ([`:423-426`](../xbot_driver_gps/src/radio_node.cpp#L423));
- `~/radio_write` — **raw bytes**, enqueued with the default `TxPacket::E3` mode
  ([`:417-420`](../xbot_driver_gps/src/radio_node.cpp#L417)), so a raw write is still subject to the TX-window
  rules and still extends the window on success ([`:402-406`](../xbot_driver_gps/src/radio_node.cpp#L402)).

The radio is half-duplex and the node enforces it with an **RTR window**: an E3 packet may be transmitted when
a window is open — opened by any inbound non-ACK E3 ([`:189-195`](../xbot_driver_gps/src/radio_node.cpp#L189))
or by a successful E3 transmit ([`:402-406`](../xbot_driver_gps/src/radio_node.cpp#L402)) — or when the RX
line has been idle past `rx_noactivity_timout_ms`
([`:295-308`](../xbot_driver_gps/src/radio_node.cpp#L295)). Note the comment at
[`radio_node.cpp:66`](../xbot_driver_gps/src/radio_node.cpp#L66) says the window opens *"when RTR (key 0x0900)
received"* — **the code opens it on any non-ACK E3, and no code anywhere handles key `0x0900`.** Match the
code. Timing parameters, all defaulted and none shipped: `rx_noactivity_timout_ms` 2000 (the parameter name
has a typo — *timout*), `rx_tx_delay_ms` 25, `tx_window_ms` 100, `tx_air_baudrate` 19200, `rtr_mode` true
([`:439-445`](../xbot_driver_gps/src/radio_node.cpp#L439)). The air rate is 19200 while the serial rate is
115200, so the node sleeps `bytes × 8 / air_baudrate` after each write
([`:399-400`](../xbot_driver_gps/src/radio_node.cpp#L399)); a partial write is re-queued at the head of the
buffer ([`:388-396`](../xbot_driver_gps/src/radio_node.cpp#L388)).

**What happens when two want the radio:** nothing negotiates it. A second process opening the same port gets
a serial exception; within `radio_node`, two ROS writers share one FIFO TX queue, and RSSI queries jump the
queue (`push_front`) while E3 packets wait at the back
([`:93-96`](../xbot_driver_gps/src/radio_node.cpp#L93)). If the port is not open, the whole TX queue is
discarded with a throttled warning ([`:320-323`](../xbot_driver_gps/src/radio_node.cpp#L320)).

## The inbound action path is dead as shipped — do not "fix" it by widening the guard

This is the defect a reader must be able to see. The four facts:

1. `on_rx_e3kv` dispatches inbound commands **only** for `SET` with key in `0x0200-0x02FF`
   ([`xbot_monitoring.cpp:761-775`](../xbot_monitoring/src/xbot_monitoring.cpp#L761)). Anything outside that
   range is dropped **without a log line** — there is no `else`.
2. The lookup table `e3_key_to_action` is built from registered actions
   ([`:786-793`](../xbot_monitoring/src/xbot_monitoring.cpp#L786)), and **every registered action key is
   `0x03xx`** (list above).
3. The remote is nonetheless **told** those keys: `send_e3_actions_list` publishes them with no range filter
   ([`:737-759`](../xbot_monitoring/src/xbot_monitoring.cpp#L737)).
4. The message field is documented as `0x02xx`:
   [`../xbot_msgs/msg/ActionInfo.msg:4`](../xbot_msgs/msg/ActionInfo.msg#L4) — *"E3 command key (0x02xx), 0 if
   not assigned"* — while the spec file says `0x0200-0x02FF` is *"Reserved for future command keys (ESPHome →
   ROS)"* and puts actions in `0x0300-0x03FF`.

The sets are disjoint, so **a key the remote presses in the `0x03xx` band reaches `on_rx_e3kv` and is
silently discarded.** The guard implements the spec's *reserved* range; the actions implement the spec's
*action* range; nothing bridges them. Which side is wrong is a firmware question — the base-station firmware
decides which key it actually transmits, and that firmware is not in this repository. **Widening the guard to
`0x03xx` without knowing what the remote sends risks firing actions from telemetry-shaped traffic**, since
`0x03xx` is also the range the C++ map calls Sensor.

## Consequences for the migration

- The message and service are ordinary `message_generation` files — portable as-is.
- `radio_bridge_node` uses `ros::Timer`, `ros::ServiceServer`, `std_msgs::UInt8MultiArray` — all portable,
  though `UInt8MultiArray` as the KV carrier is a type-erased seam worth replacing with a typed message.
- `radio_node`'s transport is `serial` — at the time this section was written `serial` had no
  ROS 2 target; that claim is **superseded at this tip**: `serial` was ported at H0 (it is an
  `ament_cmake` package built by colcon — the instrument state is `ros2-code` in
  `tools/PACKAGE_STATE.txt`), and `radio_node` itself was ported at H4.
- The duplicated CRC implementations and the duplicated framing are the place where a migration bug will
  land: three code paths must agree on `0xE3 | len | sender | KV | CRC-24Q`, and only one of them is tested by
  the other two.
