# SerialTraffic — one chunk of bytes observed on one serial port, with its direction.
#
# Shape is the task-63 design's literal, hwcomm-proxy-design-2026-12-08.md §1: the owner's
# three sacred fields (port / direction / data) plus the stamp the qa baseline carried
# (serial-tap-2026-12-08.md §5.4). `data` is one chunk as the driver's own read/write call
# saw it — NOT one protocol frame: export granularity is per read-chunk by design decision
# (§0 item 11), so the byte concatenation of the records is exactly the wire stream and the
# driver's own frame scanner re-frames them under replay.
#
# `std_msgs/Header` is the two-part form on purpose. The .msg type reference is
# `package/Type`; `std_msgs/msg/Header` is three parts and rosidl_adapter raises
# InvalidResourceName on it (H1 erratum, h1-brief §6.1 — the `msg` segment belongs to the
# generated C++ namespace and the include, not to the .msg). Field names are snake_case;
# nothing in plan §2g's rename census touches this file (it is new, and already legal).

std_msgs/Header stamp
string  port                    # e.g. /dev/ttyAMA1, /dev/ttyAMA4, /dev/ttyACM0
uint8   direction
uint8   DIRECTION_FROM_DEVICE=0 # bytes read from the device
uint8   DIRECTION_TO_DEVICE=1   # bytes written to the device
uint8[] data
