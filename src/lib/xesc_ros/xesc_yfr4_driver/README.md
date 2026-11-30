# xesc_yfr4_driver — the `xesc_yfr4` variant: the YardForce R4 adapter

**TIER: substantial.** Part of the [`xesc_ros` family](../README.md); read that page first for the
four-method ABI, how a variant is selected, and why `xesc_msgs` fault bits reach the whole drive system.
Structurally this is [`xesc_2040_driver`](../xesc_2040_driver/README.md) with a different payload struct — same
COBS framing, same CRC, same push model — so this page records only what differs, and the differences are the
ones that matter to safety.

Selected by `xesc_type: "xesc_yfr4"` ([`../xesc_driver/src/xesc_driver.cpp:19-20`](../xesc_driver/src/xesc_driver.cpp#L19)).
**No configuration in this repository selects it** — the only `comms_params.yaml` in the tree ships
`xesc_mini` ([`STRIGA/comms_params.yaml:17`](../../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L17))
— and it is **not offered by the config schema at all**, even though the factory accepts it
([`config/mower_config.schema.json:39-44`](../../../../config/mower_config.schema.json#L39)). The driver's own
log line names the hardware: *"Stopping xesc YardForce R4 adapter driver"*
([`xesc_yfr4_driver.cpp:76`](src/xesc_yfr4_driver.cpp#L76)).

## Wire protocol — same as the 2040, different struct

Message types `1` STATUS / `2` CONTROL / `3` SETTINGS
([`xesc_yfr4_datatypes.h:6-8`](include/xesc_yfr4_driver/xesc_yfr4_datatypes.h#L6)); COBS framing with a `0`
delimiter ([`xesc_yfr4_interface.cpp:69-71`](src/xesc_yfr4_interface.cpp#L69) receive,
[`xesc_yfr4_interface.cpp:168-170`](src/xesc_yfr4_interface.cpp#L168) transmit); CRC-16/CCITT over the decoded bytes minus the two
CRC bytes ([`:82-86`](src/xesc_yfr4_interface.cpp#L82),
[`xesc_yfr4_interface.cpp:163-166`](src/xesc_yfr4_interface.cpp#L163)); packet accepted only if
`data_size == sizeof(struct XescYFR4StatusPacket)` ([`:91`](src/xesc_yfr4_interface.cpp#L91)). The COBS code is
a second byte-identical copy of
[`../xesc_2040_driver/include/xesc_2040_driver/COBS.h`](../xesc_2040_driver/include/xesc_2040_driver/COBS.h)
(verified with `diff -q`). Serial is again **not configurable**: 115200 8N1, no flow control, 100 ms timeout
([`:5-7`](src/xesc_yfr4_interface.cpp#L5), re-asserted at [`:36-38`](src/xesc_yfr4_interface.cpp#L36)).

The status struct differs in three fields that are visible all the way to the safety supervisor
([`xesc_yfr4_datatypes.h:21-36`](include/xesc_yfr4_driver/xesc_yfr4_datatypes.h#L21)):

| | `xesc_2040` | `xesc_yfr4` |
|---|---|---|
| `voltage_input` | present | **absent** |
| `temperature_motor` | present | **absent** |
| `rpm` | **absent** — `XescState.rpm` stays 0 | **present**, measured `uint16_t` |

So this is the only variant that reports shaft speed directly: `status_.rpm = packet->rpm`
([`xesc_yfr4_interface.cpp:141`](src/xesc_yfr4_interface.cpp#L141)) →
`state_msg.state.rpm` ([`xesc_yfr4_driver.cpp:53,71`](src/xesc_yfr4_driver.cpp#L53)). The blade low-RPM
emergency compares that field
([`mower_logic.cpp:606-621`](../../../mower_logic/src/mower_logic/mower_logic.cpp#L606), see the
[`mower_logic` page](../../../mower_logic/README.md)) — meaningful here, derived-and-fragile for `xesc_mini`,
and always zero for `xesc_2040`. Conversely, `voltage_input` and `temperature_motor` are **never assigned** by
this variant ([`xesc_yfr4_driver.cpp:38-73`](src/xesc_yfr4_driver.cpp#L38)), so anything reading them sees 0 —
including the `mower_msgs::ESCStatus` copy of `temperature_motor`
([`mower_comms.cpp:331`](../../../mower_comms/src/mower_comms.cpp#L331)).

## Fault bits: a wider set than the 2040, narrower than `xesc_msgs`

Ten bits, adding `FAULT_INTERNAL_ERROR` and `FAULT_OPEN_LOAD` to the eight the 2040 defines
([`xesc_yfr4_datatypes.h:10-19`](include/xesc_yfr4_driver/xesc_yfr4_datatypes.h#L10)). `fault_code` is passed
through raw ([`xesc_yfr4_driver.cpp:54,72`](src/xesc_yfr4_driver.cpp#L54)) — no translation, unlike
[`vesc_driver`](../vesc_driver/README.md). The two extra bits correspond to the `xesc_msgs` constants
`XESC_FAULT_INTERNAL_ERROR` and `XESC_FAULT_OPEN_LOAD`
([`../xesc_msgs/msg/XescState.msg:10-11`](../xesc_msgs/msg/XescState.msg#L10)), which **only this variant and
the hoverboard/ODrive stacks ever set** — see the [family page](../README.md) for why those constants escape
this package.

## Parameters — four, all mandatory

`serial_port`, `motor_current_limit`, `min_pcb_temp`, `max_pcb_temp` — each throws
`ros::InvalidParameterException` if missing
([`xesc_yfr4_driver.cpp:17-32`](src/xesc_yfr4_driver.cpp#L17)). They form a three-field SETTINGS packet
([`xesc_yfr4_datatypes.h:47-54`](include/xesc_yfr4_driver/xesc_yfr4_datatypes.h#L47)) sent by `update_settings`
([`xesc_yfr4_interface.cpp:213-231`](src/xesc_yfr4_interface.cpp#L213)).

There is **no hall table, no acceleration, no motor-temperature limits** here — the 2040's eleven required
parameters shrink to four. That is the practical difference between the two adapters: the 2040 variant
configures a motor controller, this one configures a protection envelope.

## Push model, and no firmware handshake

One `rx_thread`, no request loop ([`:183-188`](src/xesc_yfr4_interface.cpp#L183)); the board pushes STATUS.
On open: `sleep(1)` *"wait for controller to boot"*, then `CONNECTED` unconditionally, then `send_settings()`
([`:39-43`](src/xesc_yfr4_interface.cpp#L39)). Settings are re-sent whenever the board reports
`FAULT_UNINITIALIZED` ([`:144-147`](src/xesc_yfr4_interface.cpp#L144)). The connection enum has two values,
`DISCONNECTED = 0` and `CONNECTED = 3`
([`xesc_yfr4_interface.h:26-28`](include/xesc_yfr4_driver/xesc_yfr4_interface.h#L26)) — the `WAITING_FOR_FW`
and `CONNECTED_INCOMPATIBLE_FW` states exist only in
[`vesc_driver`](../vesc_driver/README.md), which is the only variant that checks firmware.

`getStatusBlocking` waits on a condition variable **with no timeout**
([`:206-211`](src/xesc_yfr4_interface.cpp#L206)) — a silent board blocks the caller forever. `mower_comms`
uses the non-blocking `getStatus`, so the product does not depend on it; the `xesc_driver_node` path does.

## Hazards

- **`stop()` deletes the interface and does not null the pointer**
  ([`xesc_yfr4_driver.cpp:75-79`](src/xesc_yfr4_driver.cpp#L75)), and the class has **no destructor** — a
  second `stop()` or any `getStatus()` after `stop()` dereferences freed memory. **Not verified at runtime**;
  needs a build and a shutdown test.
- `status_.connection_state` is read and written **outside `status_mutex_`** in the receive path
  ([`:33`](src/xesc_yfr4_interface.cpp#L33), [`:42`](src/xesc_yfr4_interface.cpp#L42), and the check at
  [`:130`](src/xesc_yfr4_interface.cpp#L130) immediately before the lock at
  [`:131`](src/xesc_yfr4_interface.cpp#L131)).
- Same **variable-length array** receive buffer as the 2040 — `size_t buffer_size = 1000; uint8_t
  buffer[buffer_size];` ([`:20-22`](src/xesc_yfr4_interface.cpp#L20)) — a GCC extension, with overflow handled
  by resetting the read index ([`:61-66`](src/xesc_yfr4_interface.cpp#L61)).
- One byte at a time from the serial port ([`:53`](src/xesc_yfr4_interface.cpp#L53)).
- `serial` has no ROS 2 target, so this variant needs a transport replacement regardless of what happens to
  the protocol.

## Licence

Apache-2.0 via the family ([`../LICENSE`](../LICENSE),
[`package.xml`](package.xml)). Unlike [`vesc_driver`](../vesc_driver/README.md), these files carry **no
upstream copyright headers at all** — no SoftBank, no MIT — so the family-level Apache-2.0 statement is the
only licence record for this package's sources.
