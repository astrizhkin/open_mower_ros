# `serial` — vendored POSIX serial library

**Tier: vendored third-party library** (a leaf, not a contract package). Decision record:
`team/epic/epic-1-ros2/plan.md` §3b. Step that created it: `hardware-ladder-2026-12-07.md` §5 H0.

This is `wjwwood/serial` — the serial library the mower already runs on the ROS 1 line —
committed into this tree as an `ament_cmake` package so the ROS 2 port changes nothing at the
seven `serial::Serial` call sites. It is **not** a ROS library: it is plain POSIX termios with
exception-throwing I/O, and it has **no ROS dependency** in either direction. The package is
named `serial` so `#include <serial/serial.h>` keeps resolving.

## Provenance

| | |
|---|---|
| upstream | https://github.com/wjwwood/serial |
| pinned commit | `69e0372cf0d3796e84ce9a09aff1d74496f68720` (2022-03-08, *"Move License text to separate LICENSE file (#261)"*) |
| licence | MIT — `LICENSE` here is the upstream text, unmodified |
| local edits to upstream sources | none. The five files are byte-for-byte upstream at that commit |

**Why the master tip and not the `1.2.1` tag.** `git describe` at that commit says
`1.2.1-41-g69e0372`: the tip is 41 commits past the last tag, and the Boost removal (#235,
2021-06-10) is inside that gap. Pinning the tag would vendored Boost-era code; pinning the
tip is what plan §3b.4 measured — its five byte sizes match this commit exactly, file for
file. Upstream's own `package.xml` declares `1.2.1` at this commit, which is why the version
in our manifest reads 1.2.1 even though the SHA is not the tag.

`CMakeLists.txt` is ours, not upstream's: upstream's used `find_package(catkin)` for
packaging and install destinations only, and ament_cmake replaces that.

## What is vendored, and what is deliberately absent

Five files: `include/serial/serial.h`, `include/serial/impl/unix.h`,
`include/serial/v8stdint.h`, `src/serial.cc`, `src/impl/unix.cc`.

Not vendored: `src/impl/win.cc`, `include/serial/impl/win.h`, and the
`src/impl/list_ports/list_ports_{linux,osx,win}.cc` trio — arm64 Linux only, and nothing
in this repository calls the port-enumeration function. Measured at the pinned commit that
function is `std::vector<PortInfo> serial::list_ports()` (declared at `serial.h:771`,
defined only in those list_ports files); plan §3b.3's table row names it `getPorts()`, and
there is **no symbol of that name at this commit** — the row's conclusion ("not used") is
right, its symbol name is not. `grep -rn list_ports src/` excluding this package returns
nothing, so the declaration here has no definition and a future call fails at **link** time,
not silently.

## Contract

- **Plain POSIX termios**, configured by `src/impl/unix.cc` — raw mode, no flow control by
  default, `VMIN=0`/`VTIME=0`, reads driven by `select()` plus the library's own timer.
- **Throwing I/O.** `open`, `read`, `write` and friends throw `serial::IOException`,
  `serial::PortNotOpenedException` or `serial::SerialException`. The hot-plug reconnect
  loops in the drivers depend on this: `isOpen()` alone does not detect a dead peer.
- **Timeout-bounded reads** through `setTimeout()` — `read(buf, n)` returns short (or zero)
  once the timeout elapses instead of blocking forever on a silent board.
- Raw-pointer `read(uint8_t*, size_t)` / `write(const uint8_t*, size_t)` and `available()`.

## Test

`test/loopback_test.cpp` is a pty loopback: it opens a pty pair, writes and reads bytes in
both directions, and shows `setTimeout` bounding a read on a silent port. It runs under
`BUILD_TESTING` only, so it never rides into an install prefix.

```bash
cd /ws && colcon build --merge-install --packages-select serial && \
  colcon test --merge-install --packages-select serial && colcon test-result --verbose
```

## Consumers

The seven `serial::Serial` call sites named in plan §3b.3 — `mower_comms.cpp`,
`hoverboard.cpp`, `vesc_interface.cpp`, `xesc_2040_interface.cpp`,
`xesc_yfr4_interface.cpp`, `xbot_driver_gps/src/radio_node.cpp`,
`xbot_driver_gps/src/devices/serial_gps_device.cpp` — port with
their serial code unchanged. **Count as of 2026-12-15:** two of those seven files are gone —
`xesc_2040_interface.cpp` and `xesc_yfr4_interface.cpp` were deleted with their packages (owner
ruling, board task-136) — so **five** call sites remain in this tree; the list above is the plan
§3b.3 census, not a present-day inventory. None of them is switched to this package by H0: the
dependency lines land with the driver ports themselves (H1+), so as of this step the
package builds and stands alone.
