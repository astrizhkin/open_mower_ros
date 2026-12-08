# vesc_driver — the `xesc_mini` variant: VESC binary packets over serial

**TIER: substantial.** Part of the [`xesc_ros` family](../README.md); read that page first for the
four-method ABI, how a variant is selected, and why `xesc_msgs` fault bits reach the whole drive system. This
page is only about what `xesc_mini` does differently.

Selected by `xesc_type: "xesc_mini"` — the value this repository actually ships
([`STRIGA/comms_params.yaml:17`](../../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L17)).
Despite the package name, it is not a generic VESC integration: it is a **motor-controller client with one
control mode in use** (duty cycle) and a **hard firmware-version gate** described below.

## What it replaces

This file replaces the upstream `vesc_driver` README, which is **stale in two ways worth knowing before you
trust it**: it says the driver "publishes all states using `vesc_msgs`" — this fork uses
[`xesc_msgs`](../xesc_msgs/msg/XescState.msg) and implements
[`xesc_interface`](../xesc_interface/include/xesc_interface/xesc_interface.h), and `vesc_msgs` is not a
dependency of this package — and it lists `nodelet` among the dependencies, which
[`package.xml`](package.xml) does not declare. What it does get right is the internal layering, which is still
the shape of the code:

```
vesc_driver
 -> vesc_interface
    |-> vesc_packet_factory
    |-> vesc_packet
```

## Wire protocol

VESC binary packets, as in the upstream Vedder protocol:

- **frame**: start-of-frame byte whose *value is the payload length* when it is small — `2` for a
  1-byte-length frame, `3` for a 2-byte-length frame
  ([`vesc_packet.h:86-87`](include/vesc_driver/vesc_packet.h#L86)); minimum frame 5 bytes, maximum
  `6 + 1024` ([`:83-85`](include/vesc_driver/vesc_packet.h#L83));
- **checksum**: CRC-16, polynomial `0x1021`, init `0`, no reflection —
  `boost::crc_optimal<16, 0x1021, 0, 0, false, false>`
  ([`vesc_packet.h:93`](include/vesc_driver/vesc_packet.h#L93));
- **command ids**: the `COMM_PACKET_ID` enum
  ([`data_map.h:23-40+`](include/vesc_driver/data_map.h#L23)) — `COMM_FW_VERSION`, `COMM_GET_VALUES`,
  `COMM_SET_DUTY`, `COMM_SET_CURRENT`, `COMM_SET_CURRENT_BRAKE`, `COMM_SET_ERPM`, `COMM_SET_POS`, …;
- **resync**: the receive thread scans for a start byte and discards leading garbage, reporting
  *"Out-of-sync with VESC, unknown data leading valid frame. Discarding N bytes."*
  ([`vesc_interface.cpp:132-137`](src/vesc_interface.cpp#L132)); a bad checksum is reported and the byte is
  skipped ([`vesc_packet_factory.cpp:140-145`](src/vesc_packet_factory.cpp#L140)).

**Serial settings are not parameters.** The port is opened at **115200 baud, 8N1, no flow control, 100 ms
read timeout**, hard-coded in the constructor
([`vesc_interface.cpp:41-43`](src/vesc_interface.cpp#L41)). Only `serial_port` is configurable
([`vesc_driver.cpp:44-47`](src/vesc_driver.cpp#L44)) — missing it is `ROS_FATAL` plus a thrown
`ros::InvalidParameterException`.

## Who polls what, and the firmware gate

Two `pthread`s are started by `start()` ([`vesc_interface.cpp:304-311`](src/vesc_interface.cpp#L304)) —
this is the threading model the fork's README said it disliked in upstream and rewrote:

- **`update_thread`** sleeps `state_request_millis` (**default 20 ms → 50 Hz**,
  [`vesc_interface.h:105`](include/vesc_driver/vesc_interface.h#L105)) and then: while `WAITING_FOR_FW` it
  requests the firmware version **at most every 250 ms**
  ([`vesc_interface.cpp:66-71`](src/vesc_interface.cpp#L66)); once connected it sends `COMM_GET_VALUES`
  every cycle ([`:72-76`](src/vesc_interface.cpp#L72)).
- **`rx_thread`** owns the port: if it is not open it retries **every second**
  ([`:95-108`](src/vesc_interface.cpp#L95)), then reads, deframes and dispatches. A serial exception sets
  `DISCONNECTED` and closes for reconnect ([`:178-189`](src/vesc_interface.cpp#L178)); **1000 ms with no
  response** clears the buffer and drops back to `WAITING_FOR_FW`
  ([`:190-200`](src/vesc_interface.cpp#L190)).

> **The firmware gate.** A board is `CONNECTED` only if it reports firmware **exactly 5.3**; anything else is
> `CONNECTED_INCOMPATIBLE_FW` ([`vesc_interface.cpp:252-257`](src/vesc_interface.cpp#L252)). That is the only
> version check in the family, and it is invisible from the ROS surface: `mower_comms` deliberately treats
> `CONNECTED_INCOMPATIBLE_FW` as *not disconnected*
> ([`mower_comms.cpp:306-308`](../../../mower_comms/src/mower_comms.cpp#L306)), so a VESC running 5.1 or 6.x
> works, and the only trace is the log line *"got FW from VESC m.n"*
> ([`vesc_interface.cpp:248-250`](src/vesc_interface.cpp#L248)). Nothing in this repository says which
> firmware the shipped boards carry.

## Parameters

| parameter | required | notes |
|---|---|---|
| `serial_port` | **yes** — throws | [`vesc_driver.cpp:44-47`](src/vesc_driver.cpp#L44) |
| `motor_pole_pairs` | no — **warns and assumes 4** | [`:50-52`](src/vesc_driver.cpp#L50); `0` is forced to `1` ([`:54-57`](src/vesc_driver.cpp#L54)) |
| `duty_cycle_min` / `duty_cycle_max` | no | the only `CommandLimit` instantiated, [`:41`](src/vesc_driver.cpp#L41); the generic lookup is `<name>_min` / `<name>_max` ([`:196,215`](src/vesc_driver.cpp#L196)) |

`motor_pole_pairs` is not cosmetic: `rpm` is **derived**, `speed_erpm / pole_pairs`
([`:182`](src/vesc_driver.cpp#L182)), and that value is what the blade low-RPM emergency compares against
([`mower_logic.cpp:606-621`](../../../mower_logic/src/mower_logic/mower_logic.cpp#L606), see the
[`mower_logic` page](../../../mower_logic/README.md)).

## How it implements the ABI, and where it diverges

| ABI method | this variant |
|---|---|
| `getStatus` | copies the cached struct, converting connection state and fault code ([`vesc_driver.cpp:147-164`](src/vesc_driver.cpp#L147)) |
| `getStatusBlocking` | waits on a condition variable for the next `COMM_GET_VALUES` ([`vesc_interface.cpp:331-336`](src/vesc_interface.cpp#L331)) |
| `setDutyCycle` | sends `COMM_SET_DUTY` ([`vesc_driver.cpp:185-187`](src/vesc_driver.cpp#L185)) |
| `stop` | `setDutyCycle(0.0)`, stop both threads, `pthread_join` ([`vesc_interface.cpp:313-324`](src/vesc_interface.cpp#L313)) — **does not delete the interface**, unlike the other two variants |

Divergences that are the porting cost:

- **It is the only poll-driven variant.** The 2040 and YFR4 adapters are pushed by their boards; here a 50 Hz
  request loop drives everything, so a replacement has to either keep the polling or change the board.
- **It is the only variant with a real connection-state machine** — four states including `WAITING_FOR_FW` and
  `CONNECTED_INCOMPATIBLE_FW` ([`vesc_interface.h:60-65`](include/vesc_driver/vesc_interface.h#L60)). The other
  two use a two-state enum that merely reuses the same numbers.
- **Fault codes are translated, and lossily.** ~30 VESC fault codes collapse into a handful of
  `xesc_msgs` bits, and the `default:` branch returns `XESC_FAULT_UNINITIALIZED`
  ([`vesc_driver.cpp:82-140`](src/vesc_driver.cpp#L82)) — an unmapped VESC fault therefore looks like an
  initialization fault, which `mower_comms` treats as a generic ERROR.
- **Rich data is read and then dropped.** `VescStatusStruct` carries `current_motor`, `charge_drawn/regen`,
  `energy_drawn/regen`, `displacement`, `distance_traveled`
  ([`vesc_interface.h:67-89`](include/vesc_driver/vesc_interface.h#L67)); `xesc_msgs::msg::XescState` has no field
  for most of them, so they never leave the package.
- **`VescInterface` can also set current, brake, speed and position**
  ([`vesc_interface.cpp:288-302`](src/vesc_interface.cpp#L288)) — **none of that is reachable through
  `xesc_interface`**, which only has `setDutyCycle`. Dead capability, not a feature.

## Licence and provenance

Apache-2.0 for the package ([`package.xml`](package.xml), [`../LICENSE`](../LICENSE)); the sources carry
**SoftBank Corp. 2019 BSD-3-clause** headers with a note that the code was developed by Michael T. Boulet at
MIT under BSD-3 until Dec 2016 ([`vesc_interface.cpp:1-34`](src/vesc_interface.cpp#L1)), while
[`data_map.h:1-15`](include/vesc_driver/data_map.h#L1) carries an **Apache-2.0** header — the two licences sit
side by side inside this package. Keep both notices if the files move.

## Hazards

- `stop()` then any other call is fine here, but the *other two variants* delete their interface in `stop()`
  without nulling the pointer — see their pages.
- The mutex that the upstream TODO complained about is real and present: `serial_tx_mutex_`, *"since multiple
  threads will call the send() function"* ([`vesc_interface.h:160-161`](include/vesc_driver/vesc_interface.h#L160)).
  `send()` returns `false` silently when the port is closed or a write is short
  ([`vesc_interface.cpp:263-273`](src/vesc_interface.cpp#L263)) — **a dropped duty-cycle command is not
  reported to the caller**.
- The closing namespace comment reads `namespace xesc_2040_driver`
  ([`vesc_interface.cpp:339`](src/vesc_interface.cpp#L339),
  [`vesc_interface.h:170`](include/vesc_driver/vesc_interface.h#L170)) — copy-paste residue; the namespace is
  `vesc_driver`.
- `serial` has no ROS 2 target, so this variant needs a transport replacement regardless of what happens to
  the protocol.
