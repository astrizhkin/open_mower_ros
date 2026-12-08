# xesc_2040_driver — the `xesc_2040` variant: COBS-framed struct images

**TIER: substantial.** Part of the [`xesc_ros` family](../README.md); read that page first for the
four-method ABI, how a variant is selected, and why `xesc_msgs` fault bits reach the whole drive system.

Selected by `xesc_type: "xesc_2040"` ([`../xesc_driver/src/xesc_driver.cpp:15-16`](../xesc_driver/src/xesc_driver.cpp#L15)).
**No configuration in this repository selects it** — the only `comms_params.yaml` in the tree ships
`xesc_mini` ([`STRIGA/comms_params.yaml:17`](../../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L17))
— so treat this page as documentation of a kept-for-one-build path, not of the shipped drive chain. It is also
the variant the config schema half-offers (`xesc_2040_w_r4ma`, which the factory rejects — see the family page).

## Wire protocol

Three message types — `1` STATUS, `2` CONTROL, `3` SETTINGS
([`xesc_2040_datatypes.h:6-8`](include/xesc_2040_driver/xesc_2040_datatypes.h#L6)) — each of which is
**the in-memory C struct, sent as bytes**:

```c
#pragma pack(push, 1)
struct Xesc2040StatusPacket { uint8_t message_type; uint32_t seq; uint8_t fw_major, fw_minor;
    double voltage_input, temperature_pcb, temperature_motor, current_input, duty_cycle;
    uint32_t tacho, tacho_absolute; bool direction; int32_t fault_code; uint16_t crc; } __attribute__((packed));
```
([`xesc_2040_datatypes.h:19-35`](include/xesc_2040_driver/xesc_2040_datatypes.h#L19)).

- **framing**: COBS, with a literal `0` byte as the packet delimiter
  ([`xesc_2040_interface.cpp:72-74`](src/xesc_2040_interface.cpp#L72) for receive,
  [`:177-180`](src/xesc_2040_interface.cpp#L177) for transmit). The COBS implementation is
  [`include/xesc_2040_driver/COBS.h`](include/xesc_2040_driver/COBS.h) — **byte-identical to the copy in
  [`../xesc_yfr4_driver/include/xesc_yfr4_driver/COBS.h`](../xesc_yfr4_driver/include/xesc_yfr4_driver/COBS.h)**
  (verified with `diff -q`), so the two variants each compile their own copy.
- **checksum**: CRC-16/CCITT (`boost::crc_ccitt_type`) over the decoded bytes with the 2 CRC bytes excluded
  ([`:85-90`](src/xesc_2040_interface.cpp#L85) receive,
  [`:172-175`](src/xesc_2040_interface.cpp#L172) transmit). Note the comment at
  [`:86`](src/xesc_2040_interface.cpp#L86) says the type byte is skipped, but the code starts at offset `0` —
  **the code includes it**. Match the code, not the comment.
- **size is the type check**: a STATUS packet is accepted only if
  `data_size == sizeof(struct Xesc2040StatusPacket)`
  ([`:95`](src/xesc_2040_interface.cpp#L95)); anything else logs *"Got packet with wrong size"*. A board
  firmware that adds one field to the status struct breaks the driver with no version negotiation.
- **the image is host-native**: `double` is 8-byte IEEE little-endian as the sending machine lays it out, and
  `bool` is whatever the compiler chose. This protocol only works because both ends are the same
  architecture. Any port that changes endianness or `bool` width changes the wire format silently.
- **serial settings are not parameters**: 115200 8N1, no flow control, 100 ms timeout
  ([`:5-8`](src/xesc_2040_interface.cpp#L5)), re-asserted on each open
  ([`:38-42`](src/xesc_2040_interface.cpp#L38)).

## Push, not poll

There is **one thread** (`rx_thread`, [`:192-197`](src/xesc_2040_interface.cpp#L192)) and **no request loop**:
the board sends STATUS unsolicited, and the driver only ever transmits CONTROL and SETTINGS. That is the single
biggest structural difference from [`vesc_driver`](../vesc_driver/README.md), which polls at 50 Hz.

Consequences worth writing down:

- **there is no firmware handshake.** On open the driver sleeps 1 s *"wait for controller to boot"* and then
  sets `CONNECTED` unconditionally ([`:43-45`](src/xesc_2040_interface.cpp#L43)). The connection enum has two
  values only — `DISCONNECTED = 0`, `CONNECTED = 3`
  ([`xesc_2040_interface.h:26-29`](include/xesc_2040_driver/xesc_2040_interface.h#L26)) — deliberately reusing
  the `xesc_msgs` numbering but skipping `WAITING_FOR_FW` and `CONNECTED_INCOMPATIBLE_FW`.
- **settings are pushed, twice**: once at connect
  ([`:46`](src/xesc_2040_interface.cpp#L46)) and again whenever the board reports
  `FAULT_UNINITIALIZED` ([`:152-155`](src/xesc_2040_interface.cpp#L152)). So the ROS parameters are not just
  read — they **configure the board**.
- `getStatusBlocking` waits on a condition variable **with no timeout**
  ([`:215-220`](src/xesc_2040_interface.cpp#L215)). If the board stops talking, the caller blocks forever.
  `mower_comms` uses the non-blocking `getStatus`, so the product does not depend on this — but the
  `xesc_driver_node` path does.

## Parameters — all eleven are mandatory

Every one of these throws `ros::InvalidParameterException` if absent
([`xesc_2040_driver.cpp:24-65`](src/xesc_2040_driver.cpp#L24)):

`serial_port` · `hall_table_0` … `hall_table_7` · `motor_current_limit` · `acceleration` · `has_motor_temp` ·
`min_motor_temp` · `max_motor_temp` · `min_pcb_temp` · `max_pcb_temp`

They are collected into a SETTINGS packet
([`xesc_2040_datatypes.h:47-58`](include/xesc_2040_driver/xesc_2040_datatypes.h#L47)) and sent by
`update_settings` ([`xesc_2040_interface.cpp:232-252`](src/xesc_2040_interface.cpp#L232)). Compare
[`vesc_driver`](../vesc_driver/README.md), which needs **one** required parameter — the divergence in
configuration burden between two variants of the same ABI is itself a porting cost.

The commented-out block in the shipped parameter file
([`STRIGA/comms_params.yaml:25-37`](../../../open_mower/params/hardware_specific/STRIGA/comms_params.yaml#L25))
is exactly this variant's parameter set, left there as a template for a 2040 build.

## What it puts on the wire, and what it never fills

`getStatus` / `getStatusBlocking` copy twelve fields into `xesc_msgs::msg::XescState`
([`xesc_2040_driver.cpp:79-117`](src/xesc_2040_driver.cpp#L79)). **`rpm` is never
assigned** — for this variant `XescState.rpm` is always `0`. That matters because the blade low-RPM emergency
compares that field ([`mower_logic.cpp:606-621`](../../../mower_logic/src/mower_logic/mower_logic.cpp#L606),
see the [`mower_logic` page](../../../mower_logic/README.md)): `xesc_mini` derives it from eRPM and
`motor_pole_pairs`, `xesc_yfr4` measures it, and **this variant does not produce it at all**.

`fault_code` is passed through raw ([`:96`](src/xesc_2040_driver.cpp#L96)) — no
translation, unlike `vesc_driver`. The board's bit values are defined in
[`xesc_2040_datatypes.h:10-17`](include/xesc_2040_driver/xesc_2040_datatypes.h#L10) and **stop at 8 bits**:
there is no `FAULT_INTERNAL_ERROR` and no `FAULT_OPEN_LOAD`, which the YFR4 variant defines
([`../xesc_yfr4_driver/include/xesc_yfr4_driver/xesc_yfr4_datatypes.h:18-19`](../xesc_yfr4_driver/include/xesc_yfr4_driver/xesc_yfr4_datatypes.h#L18)).
The `xesc_msgs` constants those map to are shared with the hoverboard and ODrive stacks — see the
[family page](../README.md).

## Hazards

- **`stop()` deletes the interface and does not null the pointer**
  ([`xesc_2040_driver.cpp:119-124`](src/xesc_2040_driver.cpp#L119)), and the class has **no
  destructor**. A second `stop()`, or any `getStatus()` after `stop()`, dereferences freed memory.
  **Not verified at runtime** — it needs a build and a shutdown test.
- `status_.connection_state` is written in `rx_thread` **without holding `status_mutex_`**
  ([`xesc_2040_interface.cpp:36`](src/xesc_2040_interface.cpp#L36),
  [`:45`](src/xesc_2040_interface.cpp#L45)) while every other access locks it.
- The receive buffer is a **variable-length array** — `size_t buffer_size = 1000; uint8_t buffer[buffer_size];`
  ([`:23-24`](src/xesc_2040_interface.cpp#L23)) — a GCC extension, not standard C++, and it overflows to a
  reset rather than growing ([`:64-70`](src/xesc_2040_interface.cpp#L64)).
- Serial is read **one byte at a time** ([`:56`](src/xesc_2040_interface.cpp#L56)); the loop is bounded by the
  board's push rate, not by anything here.
- `serial` has no ROS 2 target, so this variant needs a transport replacement regardless of what happens to
  the protocol.
