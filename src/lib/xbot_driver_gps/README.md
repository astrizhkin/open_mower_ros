# xbot_driver_gps — the RTK chain, and the clone every build performs

**TIER: contract.** This package is the robot's only source of absolute position, and it is the package that
makes a clean build require network access to GitHub. Read it before touching the GPS parameters, the radio
config, or anything that consumes `xb_pose`.

Upstream attribution: the driver is Clemens Elflein's, MIT-licensed
([`LICENSE`](LICENSE), [`package.xml:6-9`](package.xml#L6)), with the copyright header still on
[`src/driver_gps_node.cpp:1-4`](src/driver_gps_node.cpp#L1). This page replaces the upstream README, whose
Configuration section still reads *"TODO"* and whose topic list names two topics this node does not publish
— see [Stale upstream claims](#stale-upstream-claims).

## ROS 2 status on this branch — read this before the rest

**H4 (task-69) built the two node targets.** The manifest is `ament_cmake`,
`CMakeLists.txt` generates `srv/SetDatumSrv.srv` **and** declares
`add_executable(driver_gps_node …)` + `add_executable(radio_node …)`, both installed to `bin`
(the names the launch tree and `EXPECTED_NODES.hardware.txt:20-21` pin). The package state line
`tools/package_state.py` writes is no longer `interfaces-only`; read the generated
`tools/PACKAGE_STATE.txt` rather than this page for the current string.

**The headline of this page is true again: every clean build of this package clones NemaTode from
GitHub.** That returned with the node target, by owner decision (ladder G2 — keep the build-time
fetch), at the old pin `66cc95850cda40b4a29e513ba455848217cc900b`, `GIT_SHALLOW OFF`, install step
skipped, direct static-library link — the pre-port shape at `fbcabca^`. **A failed fetch is an
environment failure: report it, do not vendor the sources, do not edit `CMakeLists.txt` to dodge
it.**

**Why the shape is what it is:** `mower_map` includes the generated `SetDatumSrv` type at compile
time, so the type had to exist on the ROS 2 line; the coordinator ruling at task-263 converted the
manifest without a target, and H4 turned the 18 unbuilt sources into built targets while leaving
that interface exactly where it was (same package, same spelling, the `longitute` typo preserved —
it is on the wire).

**Two things the port preserved deliberately:**

- The field typo **`longitute`** in `SetDatumSrv.srv` is kept verbatim. It is on the wire: rosidl puts
  the field name into the serialised message, so a client built against the ROS 1 definition sends
  `longitute`. Renaming it is a wire-format break, not a cleanup.
- The driver's dependencies are now **declared** — `serial`, `robot_localization`, `tf2`,
  `tf2_geometry_msgs`, `sensor_msgs`, `e3_lib`, `hwcomm_proxy`, `rtcm_msgs`, `nmea_msgs`, plus
  `libgeographiclib-dev`/Boost as build deps, with NemaTode obtained by the fetch above. The
  interfaces-only carve-out had deliberately withheld that block (`package.xml` comment, the
  `CMakeLists.txt` "deliberately not declared" note); H4 lifted it. `rosgraph_msgs` is **not**
  declared: it was only ever needed by the radio log relay, which does not exist on Jazzy
  (`ros-jazzy-rosgraph-msgs 2.0.4` ships no `Log` message — measured, `acceptance/H4/run.md`).

**Everything below this section cites line numbers in the pre-port catkin `CMakeLists.txt`** — the
`ExternalProject_Add` block, `find_package(GeographicLib)` with the forced module path,
`catkin_package(DEPENDS GeographicLib)`, and the per-target link lines. Those lines do not exist in
the current file. The analysis they support is still valid and still unaddressed; only the pointers
are stale.

## Two executables, two configs

| executable | launched by | when |
|---|---|---|
| `driver_gps_node` (node name `xbot_driver_gps`) | [`_gps.launch:9-30`](../../open_mower/launch/include/_gps.launch#L9) | always |
| `radio_node` (node name `xbot_radio`) | [`_gps.launch:35-47`](../../open_mower/launch/include/_gps.launch#L35) | only when `OM_RADIO_MODE == 'split'` ([`:32`](../../open_mower/launch/include/_gps.launch#L32)) |

Both are `respawn="true"`; the GPS node also sets `clear_params="true"`, so its parameter set is rebuilt from
the launch file on every restart. Parameters come from
`params/hardware_specific/$(env OM_BODY)/$(env OM_RADIO_MODE)_gps_params.yaml`
([`:12`](../../open_mower/launch/include/_gps.launch#L12)) — so **the GPS parameter file is selected by the
radio mode**, and an external file can replace it entirely via `OM_EXT_GPS_PARAMS`
([`:11`](../../open_mower/launch/include/_gps.launch#L11)).

`radio_node` is documented on the [`e3_lib` module page](../e3_lib/README.md) — it owns the radio's serial port,
parses RTCM3 (`0xD3`) and E3 (`0xE3`) frames off it, and enforces the half-duplex TX window. This page covers
the GPS side and the chain between them.

## The build-time clone — what it actually costs

```cmake
ExternalProject_Add(NemaTode
    GIT_REPOSITORY https://github.com/astrizhkin/NemaTode
    GIT_TAG 66cc95850cda40b4a29e513ba455848217cc900b
    GIT_SHALLOW OFF
    BUILD_ALWAYS OFF
    INSTALL_COMMAND cmake -E echo "Skipping install step.")
```
([`CMakeLists.txt:37-52`](CMakeLists.txt#L37)).

- **A clean build needs network access to GitHub.** The clone is not vendored, not a submodule, and not
  cached in the image; `GIT_SHALLOW OFF` means it fetches full history
  ([`:44`](CMakeLists.txt#L44)).
- **`driver_gps_node` cannot link without it**: the headers come from the ExternalProject's source dir
  ([`:72-74`](CMakeLists.txt#L72)) and the link line names the built archive directly —
  `${BINARY_DIR}/libNemaTode.a` ([`:110-111`](CMakeLists.txt#L110)) — with
  `add_dependencies(driver_gps_node NemaTode)` ([`:107`](CMakeLists.txt#L107)).
- **`radio_node` does not need it** ([`:108,112`](CMakeLists.txt#L108)) — so a build failure in the clone
  produces a tree where the radio node builds and the GPS node does not. That asymmetry is worth remembering
  when a build report looks partial.
- **The pin is a source change, not a dependency bump.** It is already recorded as a repository-level hazard
  in the [root README](../../../README.md) — see the dependency table row for `NemaTode`
  ([`README.md:39`](../../../README.md#L39)), the architecture diagram
  ([`:23`](../../../README.md#L23)) and the build note *"xbot_driver_gps clones NemaTode during this build"*
  ([`:71`](../../../README.md#L71)).
- **What breaks when the pin moves:** NemaTode is the NMEA parser (`#include <nmeaparse/nmea.h>`,
  [`driver_gps_node.cpp:20`](src/driver_gps_node.cpp#L20)). It is used both by the NMEA interface and by the
  VRS feedback builder ([`NMEACommand cmd1`, `:157,183-189`](src/driver_gps_node.cpp#L157)) — so **it is
  required even when `ubx_mode` is true and no NMEA input is ever parsed**. There is no version check, no
  test, and no local copy to diff against; a moved pin changes the parser inside a binary that also carries
  the safety-relevant accuracy and heading fields.
- A second build-time requirement sits next to it: `find_package(GeographicLib REQUIRED)` after forcing a
  non-standard module path `/usr/share/cmake/geographiclib/`
  ([`:33-34`](CMakeLists.txt#L33)), exported as `catkin_package(DEPENDS GeographicLib)`
  ([`:65`](CMakeLists.txt#L65)). It is a system package, not a rosdep-resolvable one, and it is used at
  runtime for the datum maths (`Geocentric::WGS84().Reverse(...)` at
  [`:137-139`](src/driver_gps_node.cpp#L137), `DMS::Encode` at
  [`:159-162`](src/driver_gps_node.cpp#L159)).

## The RTK chain, hop by hop

```
NTRIP caster ──(TCP)──> ntrip_client_node ──/ntrip_client/rtcm──>  (no subscriber — see below)
                                                     ▲
radio (E22) ──serial──> radio_node ──/xbot_radio/rtcm──┐
                                                       └──> driver_gps_node ──serial──> u-blox receiver
u-blox ──serial──> driver_gps_node ──~xb_pose──> xbot_positioning ──> xbot_positioning/xb_pose ──> mower_logic
driver_gps_node ──/nmea (GPGGA, every 10 s)──> ntrip_client_node ──> caster   (VRS back-channel)
```

1. **Corrections in.** `driver_gps_node` subscribes to `rtcm` with an **unbounded queue** (`queue_size 0`) and
   `tcpNoDelay` ([`driver_gps_node.cpp:475-476`](src/driver_gps_node.cpp#L475)). The launch remaps that name
   to **`/xbot_radio/rtcm`** ([`_gps.launch:25`](../../open_mower/launch/include/_gps.launch#L25)), which is
   what `radio_node` publishes after a successful CRC-24Q check
   ([`radio_node.cpp:161-170,472`](../xbot_driver_gps/src/radio_node.cpp#L161)). Each message is written
   straight to the receiver: `gpsInterface->send_rtcm(...)`
   ([`:220-225`](src/driver_gps_node.cpp#L220)).
2. **The NTRIP path is half-wired in this repository.** `ntrip_client_node` publishes `rtcm` in its own
   namespace (the `rtcm` publisher in `NTRIPRosBase.__init__` of the released `ntrip_client` package's
   `ntrip_ros_base.py`, node `ns="ntrip_client"` at
   [`_ntrip_client.launch`](../../open_mower/launch/include/_ntrip_client.launch)) →
   `/ntrip_client/rtcm`. The remap that would connect it to the GPS node exists **twice, both commented out**
   ([`_gps.launch:24`](../../open_mower/launch/include/_gps.launch#L24) and
   [`:42`](../../open_mower/launch/include/_gps.launch#L42)). So as shipped, caster corrections are published
   into a topic with no subscriber, and **the receiver only ever gets corrections over the radio**. Not
   verified for a specific deployment: an external parameter file loaded through `OM_EXT_GPS_PARAMS` /
   `OM_EXT_RADIO_PARAMS` (from `PARAMS_PATH`, outside this repository) could add the remap.
   **The node is no longer vendored here.** `src/lib/ntrip_client` was a submodule pinned at upstream tag
   `1.3.0` — a catkin manifest this ROS 2 branch cannot build — and it is removed: the RTK/NTRIP client is
   the distro package `ntrip_client` (deb `ros-jazzy-ntrip-client`), pulled by `open_mower`'s
   `<exec_depend>`. The ROS 2 node's own `nmea` subscription is measured at `/ntrip_client/nmea`, and the
   ROS 2 include's remap of that name is a no-op, so the back-channel described in the next item works on
   the ROS 1 tree and **not** on the ROS 2 one (task-279, `team/epic/epic-1-ros2/artifacts/task-279/`).
3. **The VRS back-channel runs the other way.** The node publishes a `GPGGA` sentence built from the
   receiver's own lat/lon, at most once every 10 s
   ([`generate_nmea:151-192`](src/driver_gps_node.cpp#L151)), on the **absolute** topic `/nmea`
   ([`:481`](src/driver_gps_node.cpp#L481)). The NTRIP client subscribes to `nmea` (the `nmea`
   subscription in `NTRIPRosBase.run` of the released `ntrip_client` package's `ntrip_ros_base.py`) and the
   ROS 1 launch remaps it onto that same absolute name
   ([`_ntrip_client.launch:71`](../../open_mower/launch/include/_ntrip_client.launch#L71)).
   **Two nodes meet on an absolute topic
   by design** — nothing in the GPS node's own namespace reveals that its output feeds a caster.
4. **Position out.** `~xb_pose` (`xbot_msgs/AbsolutePose`) is what `xbot_positioning` consumes
   ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)); `~pose`
   (`PoseWithCovariance`) is the legacy output
   ([`driver_gps_node.cpp:482`](src/driver_gps_node.cpp#L482)).
5. **Diagnostics out.** `~gnss_info` (`xbot_msgs/GNSSInfo`) is consumed by `mower_logic` at the absolute name
   `xbot_driver_gps/gnss_info` ([`mower_logic.cpp:1027`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1027)).
6. **IMU out.** `~imu` (`sensor_msgs/Imu`) is built from u-blox ESF-MEAS
   ([`driver_gps_node.cpp:351-362`](src/driver_gps_node.cpp#L351)) — the IMU comes **out of the GPS
   receiver**, which is why the receiver's configuration is a localisation question, not only a positioning
   one. **But nothing consumes it.** `xbot_positioning`'s `~imu_in` is remapped to `/imu/data_raw`
   ([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)), and that topic is
   published by `mower_comms` from the low-level board's IMU
   ([`mower_comms.cpp:1228,1008`](../../mower_comms/src/mower_comms.cpp#L1228)) — or by the simulator
   ([`mower_comms_sim.cpp:406`](../../mower_simulation/src/mower_comms_sim.cpp#L406)). The receiver's IMU is
   published on a topic with no subscriber in this repository.

## The parameter surface

All private (`~`), read in [`main:408-496`](src/driver_gps_node.cpp#L408):

| parameter | default | notes |
|---|---|---|
| `device_type` | `serial` | `serial` \| `tcp` \| `file`; anything else → `return 2` ([`:436-453`](src/driver_gps_node.cpp#L436)) |
| `serial_port` | `/dev/ttyACM0` | [`:440`](src/driver_gps_node.cpp#L440); overridden by `OM_GPS_PORT` ([`_gps.launch:14`](../../open_mower/launch/include/_gps.launch#L14)) |
| `baudrate` | **38400** | [`:439`](src/driver_gps_node.cpp#L439); `OM_GPS_BAUDRATE` overrides |
| `tcp_host` / `tcp_port` | empty / empty | **`tcp_port` is a string parameter** ([`:445`](src/driver_gps_node.cpp#L445), and `_gps.launch:17` declares `type="string"`) |
| `filename` | `/dev/null` | only with `device_type: file` ([`:449`](src/driver_gps_node.cpp#L449)) |
| `ubx_mode` | `true` | set from `OM_GPS_PROTOCOL` ([`_gps.launch:20`](../../open_mower/launch/include/_gps.launch#L20)) |
| `mode` | `absolute` | `absolute` requires `datum_lat`/`datum_long`/`datum_height`, else `return 2` ([`:455-468`](src/driver_gps_node.cpp#L455)) |
| `datum_lat` / `datum_long` / `datum_height` | — | from `OM_DATUM_*` ([`_gps.launch:21-23`](../../open_mower/launch/include/_gps.launch#L21)) |
| `verbose` | `false` | enables per-message logging ([`:414-417`](src/driver_gps_node.cpp#L414)) |
| `radio_log_levels` | `""` | comma list `DEBUG,INFO,WARN,ERROR,FATAL`; **an unknown level throws** ([`:384`](src/driver_gps_node.cpp#L384)) |
| `publish_latency` | `true` | only takes effect with `ubx_mode` ([`:491-496`](src/driver_gps_node.cpp#L491)) |

Serial is opened at the configured baud with a **100 ms** simple timeout
([`serial_gps_device.cpp:30-43`](src/devices/serial_gps_device.cpp#L30)); `check_parameters` refuses to start
with a zero baudrate or empty port ([`:14-24`](src/devices/serial_gps_device.cpp#L14)).

Service: **`~set_datum`** (`srv/SetDatumSrv.srv`) — runtime datum change, with `revert_default` to go back to
the launch datum ([`:391-406`](src/driver_gps_node.cpp#L391)). The field is spelled **`longitute`** in the
service definition ([`srv/SetDatumSrv.srv:1`](srv/SetDatumSrv.srv#L1)) — a wire-visible typo that cannot be
changed without breaking callers.

## The GPS-good contract

`mower_logic` decides "is GPS good" **not from this package's output directly**, but from the fused pose
([`mower_logic.cpp:461-469`](../../mower_logic/src/mower_logic/mower_logic.cpp#L461)):

```cpp
return last_config.ignore_gps_errors ||
 (last_pose2D.orientation_valid && last_pose2D.position_accuracy < last_config.max_position_accuracy &&
      (last_pose2D.flags & xbot_msgs::AbsolutePose::FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE));
```

So three things must hold, and two of them originate here:

- **`orientation_valid`** comes from `state.vehicle_heading_valid`
  ([`driver_gps_node.cpp:262`](src/driver_gps_node.cpp#L262)). In UBX mode that is bit 5 of the NAV-PVT flags
  ([`ublox_gps_interface.cpp:244`](src/interfaces/ublox_gps_interface.cpp#L244)). **In NMEA mode it is
  hard-coded `false`** ([`nmea_gps_interface.cpp:127`](src/interfaces/nmea_gps_interface.cpp#L127)) — so
  **NMEA mode can never satisfy `isGpsGood()`** except with `ignore_gps_errors`, which the config file itself
  labels *"USE ONLY FOR SIMULATION!"* ([`MowerLogic.cfg:68`](../../mower_logic/cfg/MowerLogic.cfg#L68)).
  `ubx_mode` is derived from `OM_GPS_PROTOCOL` ([`_gps.launch:20`](../../open_mower/launch/include/_gps.launch#L20)),
  so setting that variable to something other than `UBX` silently makes the supervisor judge GPS bad.
- **`position_accuracy`** is `hAcc/1000` from NAV-PVT
  ([`ublox_gps_interface.cpp:214-215`](src/interfaces/ublox_gps_interface.cpp#L214)). The consumer compares
  it against `max_position_accuracy` (default **0.2 m**, range 0.01–1.0,
  [`MowerLogic.cfg:64`](../../mower_logic/cfg/MowerLogic.cfg#L64)) and **ignores
  `position_accuracy_valid`** — so a zero or stale accuracy value passes the gate. In UBX mode
  `position_accuracy_valid` is set to `true` unconditionally whenever a NAV-PVT arrives
  ([`:214`](src/interfaces/ublox_gps_interface.cpp#L214)), so the flag carries no information anyway.
- **`FLAG_SENSOR_FUSION_RECENT_ABSOLUTE_POSE`** is set by `xbot_positioning`, not here — but it depends on
  this package delivering `received_stamp` and `epoch_ms`
  ([`driver_gps_node.cpp:242-243`](src/driver_gps_node.cpp#L242)).

Consequences in the supervisor: GPS quality is published as a percentage, a **`gps_timeout`** (default 10 s)
drives `setGoodGPS`, and a bad GPS stops any behaviour that `needs_gps()`
([`mower_logic.cpp:665-690`](../../mower_logic/src/mower_logic/mower_logic.cpp#L665)). See the
[`mower_logic` page](../../mower_logic/README.md).

**There are two accuracy gates on the same number, and the stricter one wins silently.**
`xbot_positioning` drops the update entirely when `position_accuracy > max_gps_accuracy`
([`xbot_positioning.cpp:374-375`](../xbot_positioning/src/xbot_positioning.cpp#L374)) — its code default is
**0.1 m** ([`:535`](../xbot_positioning/src/xbot_positioning.cpp#L535)) while the launch file sets **0.2**
([`_localization.launch.py`](../../open_mower/launch/include/_localization.launch.py)). `mower_logic` then
applies its own `max_position_accuracy`, default **0.2**
([`MowerLogic.cfg:64`](../../mower_logic/cfg/MowerLogic.cfg#L64)). A dropped update never reaches the second
gate, so tuning one without the other produces a GPS that looks good in the supervisor and is never used, or
the reverse.

## `GNSSInfo` and the RTCM 1005 gate

The node parses **RTCM 1005** (stationary ARP) itself, bit by bit, and converts the ECEF antenna reference to
WGS-84 with GeographicLib ([`parse_rtcm1005:83-149`](src/driver_gps_node.cpp#L83)). It publishes the result
with every state update in `~gnss_info` ([`:316-338`](src/driver_gps_node.cpp#L316)): base station id, lat,
lon, height, `rtcm1005_age_sec`, `rtcm_age_sec`, satellite counts and SNR averages
([`xbot_msgs/msg/GNSSInfo.msg:5-21`](../xbot_msgs/msg/GNSSInfo.msg#L5)).

`mower_logic` gates **new-map creation** on it:

```cpp
if (!has_gnss_info || last_gnss_info.rtcm1005_age_sec <= 0 || last_gnss_info.rtcm1005_age_sec >= 60.0) → refuse
```
([`mower_logic.cpp:870-873`](../../mower_logic/src/mower_logic/mower_logic.cpp#L870)), and then passes the
base coordinates into the `mower_map` new-map service ([`:878-880`](../../mower_logic/src/mower_logic/mower_logic.cpp#L878)).
**The `<= 0` half of that test is load-bearing**: this driver publishes `0.0` for *"never received"*
([`driver_gps_node.cpp:322-324`](src/driver_gps_node.cpp#L322)). The gate is reached from the `new_map`
action, registered as E3 key `0x03E1`
([`mower_logic.cpp:966`](../../mower_logic/src/mower_logic/mower_logic.cpp#L966)) — a key that is **not listed
in the protocol spec file** [`../xbot_monitoring/e3_keys.json`](../xbot_monitoring/e3_keys.json). The divergence
between that file and the keys the behaviours actually register — **31 registered, 30 listed** — is documented
once, on the [`e3_lib` module page](../e3_lib/README.md). What this page adds is the consequence on this side of
the chain: **the gate that decides whether a map can be created at all sits behind a key the protocol spec does
not list.**

## Defects and traps

1. **`dgnss_age_sec` is always 0 in UBX mode.** `diff_age` is assigned only by the NMEA interface
   ([`nmea_gps_interface.cpp:101`](src/interfaces/nmea_gps_interface.cpp#L101)); the UBX interface never
   touches it, and `gps_state_` is zeroed once at `start()`
   ([`gps_interface.cpp:224`](src/interfaces/gps_interface.cpp#L224), member declared uninitialized at
   [`gps_interface.h:143`](src/interfaces/gps_interface.h#L143)). A consumer reading it sees *"differential age
   0 s"* — which reads as fresh corrections and actually means *not measured*.
2. **The `~pose` covariance matrix is misaligned.** The third row of the literal has four leading zeros
   ([`driver_gps_node.cpp:282-289`](src/driver_gps_node.cpp#L282)), so the **z variance is `0.0`** and
   `pow(position_accuracy, 2)` lands in the **(z, roll) cross-covariance** slot. `~pose` is the legacy output,
   which limits the blast radius — but anything that consumes it as a covariance is reading a wrong one.
3. **`radio_log_levels` writes ROS log text into the receiver's correction stream.** `log_received` subscribes
   to `radio_log_in` — remapped to **`/rosout_agg`** ([`_gps.launch:29`](../../open_mower/launch/include/_gps.launch#L29))
   — and for any message whose level bit matches, calls `send_rtcm` with the log text
   ([`driver_gps_node.cpp:227-233`](src/driver_gps_node.cpp#L227)). The shipped value is `FATAL`
   ([`:27`](../../open_mower/launch/include/_gps.launch#L27)), so **a FATAL from any node in the system is
   written to the GPS device's serial port as if it were RTCM**. The upstream README explains the intent: the
   GPS device's second port is wired to a radio module, so this is a text channel out over the radio
   (upstream README, *"Log messages … to be sent to the radio"*). It still means one log line can inject bytes
   into the receiver's input.
4. **`read_config_levels` throws on an unknown level** ([`:384`](src/driver_gps_node.cpp#L384)) from inside
   `main`, uncaught — a typo in `radio_log_levels` crashes the node at startup rather than reporting it.
5. **`motion_heading_valid` is assumed true**: *"There's no flag for that. Assume it's good"*
   ([`ublox_gps_interface.cpp:238-239`](src/interfaces/ublox_gps_interface.cpp#L238)).
6. **`position_accuracy_valid` is declared `double`, not `bool`**
   ([`gps_interface.h:59`](src/interfaces/gps_interface.h#L59)).
7. **Dependency declarations and the build disagree.** `geometry_msgs` is a CMake component
   ([`CMakeLists.txt:7`](CMakeLists.txt#L7)) with no `package.xml` entry; `nmea_msgs` is a `package.xml`
   depend ([`:33`](package.xml#L33)) with no CMake component; `Boost` is `find_package`d without `REQUIRED`
   and never linked ([`CMakeLists.txt:55-57`](CMakeLists.txt#L55)) although the code includes Boost headers
   ([`driver_gps_node.cpp:24-27`](src/driver_gps_node.cpp#L24)). **Not verified:** which transitive path makes
   the `nmea_msgs` include resolve — the build works today, but the declaration is wrong either way.
8. **`robot_localization` is used for one function**, `NavsatConversions::LLtoUTM`
   ([`ublox_gps_interface.cpp:207`](src/interfaces/ublox_gps_interface.cpp#L207)) — a whole catkin package
   pulled in for a lat/lon→UTM conversion.

## Stale upstream claims

The README this page replaces is upstream's, and three of its statements are false against this code.
**The line numbers below refer to that file as it stood at the base commit** — read it with
`git show 96e629e:src/lib/xbot_driver_gps/README.md`, since this page has replaced it:

- **Configuration** lists `use_sensor_fusion` and `position_mode`
  (upstream README `:48-49`). **Neither parameter exists anywhere in the tree**; the real ones are `mode`,
  `device_type` and `ubx_mode`. The section header still says *"Configuration: … TODO"* (`:46`).
- **Published topics** lists `/pose (geometry_msgs/Pose)` and `/pose_info (xbot_msgs/AbsolutePoseInfo)`
  (upstream README `:59-61`). The node publishes `~pose` as **`PoseWithCovariance`** and `~xb_pose` as
  **`xbot_msgs::AbsolutePose`**; there is no `pose_info` publisher and no `AbsolutePoseInfo` message in
  `xbot_msgs`.
- **`datum_lon`** (`:50`) vs the parameter actually read, **`datum_long`**
  ([`driver_gps_node.cpp:462`](src/driver_gps_node.cpp#L462)).

What upstream still gets right is the design intent — low latency by reading the UBX header then the exact
payload, congestion detection in both directions, ESF-MEAS → `sensor_msgs/Imu`, RTCM from ROS to the receiver,
and wheel-tick round-trip measurement through ESF-RAW (the three `wheel_tick_*` latency topics at
[`driver_gps_node.cpp:491-496`](src/driver_gps_node.cpp#L491)).

## ROS 2 status of the dependency surface

| dependency | used for | ROS 2 |
|---|---|---|
| `serial` | the GPS port ([`serial_gps_device.cpp`](src/devices/serial_gps_device.cpp)) and the radio port | **not ported** — needs a transport replacement |
| `NemaTode` (ExternalProject) | NMEA parse + sentence build | not packaged; and it is a **build-time network fetch** |
| `GeographicLib` | datum maths, RTCM1005 ECEF→LLH | system library, not ROS — survives |
| `robot_localization` | `LLtoUTM` only | packaged |
| `rtcm_msgs`, `nmea_msgs` | the correction and VRS topics | not in this tree; external rosdep keys |
| `xbot_msgs` | `AbsolutePose`, `GNSSInfo` | ours — see the message-pages task |
| `e3_lib` | only `radio_node` | ours — [module page](../e3_lib/README.md) |

The `pthread`-based RX/TX threads in [`gps_interface.cpp`](src/interfaces/gps_interface.cpp) and the
`GpsInterface`/`GpsDevice` split (serial, TCP, and file-backed) are the parts that port cleanly; the transport
and the clone are the parts that do not.
