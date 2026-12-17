# xbot_remote — the app-facing websocket bridge, and the transport that bypasses the mux

**Tier: contract.** New page; there was no README here. Five files: `src/xbot_remote.cpp`,
`CMakeLists.txt`, `package.xml`, `LICENSE` (MIT, Copyright (c) 2022 Clemens Elflein
([`LICENSE:1-3`](LICENSE#L1))) and a catkin-template `.gitignore` — the file set is named, not counted
by size: a per-file line count goes false the first time anyone edits the file it names.
Upstream attribution: the source header is
*"Created by Clemens Elflein on 22.11.22. Copyright (c) 2022 Clemens Elflein. All rights reserved."*
([`xbot_remote.cpp:1-3`](src/xbot_remote.cpp#L1)).

Small package, disproportionate blast radius: it is one of the ways a phone can move the wheels.

## What the node is, in one sentence

**A one-way valve: a plaintext websocket on port 9002 carrying BSON, converted to a `Twist` on
`xbot_remote/cmd_vel`.** It publishes nothing else and subscribes to nothing.

- Listener: `websocketpp::server<websocketpp::config::asio>`
  ([`:22`](src/xbot_remote.cpp#L22)) built from
  `websocketpp/config/asio_no_tls.hpp` ([`:20`](src/xbot_remote.cpp#L20)) —
  **no TLS**, `init_asio()` ([`:62`](src/xbot_remote.cpp#L62)), `set_reuse_addr(true)`
  ([`:67`](src/xbot_remote.cpp#L67)), and
  `listen(tcp::v4(), 9002)` ([`:70`](src/xbot_remote.cpp#L70)) — **IPv4, all interfaces, port 9002**.
- There is **no validate handler, no origin check and no authentication** of any kind: the only handler set is
  `set_message_handler` ([`:65`](src/xbot_remote.cpp#L65)).
- Wire format: `json::from_bson(msg->get_payload())` ([`:38`](src/xbot_remote.cpp#L38)) — **BSON only**; there is
  no JSON branch on this path, unlike MQTT where [the transport page](../../../MQTT.md) records that outbound is
  BSON-only with `<topic>/json` available only under `OM_MQTT_PUBLISH_JSON`.
- Keep-alive: a message containing the key `ka` is dropped
  ([`:41-43`](src/xbot_remote.cpp#L41)) — the Flutter app's Wi-Fi radio keep-alive.
- Payload contract: two numbers, `vx` and `vz`, mapped to `linear.x` and `angular.z`
  ([`:47-48`](src/xbot_remote.cpp#L47)). A missing or non-numeric key throws inside nlohmann and is caught by the
  `catch (std::exception&)` at ([`:50-52`](src/xbot_remote.cpp#L50)), so a malformed frame is logged as
  *"Exception during remote decoding"* and discarded — **not** treated as a stop command.
- Publisher: `xbot_remote/cmd_vel`, **queue size 1** ([`:94`](src/xbot_remote.cpp#L94)).

## It reads no parameters at all

`ros::NodeHandle paramNh("~")` is created and **never used** ([`:92`](src/xbot_remote.cpp#L92)); there is no
`.cfg`. So the port, the interface family and the field names are **compile-time constants** — the only way to
change them is to edit the file. This is the census point in its purest form: the 134-parameter census is a floor,
and this package contributes nothing to it while also having nothing to tune.

## The launch remap is what makes it a drive command

[`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py) starts it with `respawn="true"` and
remaps `/xbot_remote/cmd_vel` → **`/joy_vel`** (the same remap in
[`sim_mower_logic.launch.py`](../../open_mower/launch/sim_mower_logic.launch.py)).

`/joy_vel` has **exactly one consumer in this repository: `mower_logic` itself**, subscribed with **queue size 0**
and `tcpNoDelay` ([`mower_logic.cpp:1022`](../../mower_logic/src/mower_logic/mower_logic.cpp#L1022)), and it has
**three producers**: this node ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)),
`xbot_monitoring/remote_cmd_vel` ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)) and the gamepad
teleop ([`_teleop.launch.py`](../../open_mower/launch/include/_teleop.launch.py), whose configs set
`topic_name: joy_vel`).

**And this is where the remote-control path leaves the mux.** `twist_mux`'s inputs are the entries under
`topics:` in [`twist_mux_topics.yaml`](../../open_mower/params/twist_mux_topics.yaml) — `navigation`,
`antislip`, `uss`, `logic`, on `nav_vel`, `antislip_vel`, `uss_vel`, `logic_vel` — and its output is remapped
to `/cmd_vel` ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)). What the mux passes
on is a plain `geometry_msgs/msg/Twist` at every input and on that output — and that is a property of the
file's `use_stamped` line together with `controller_server.ros__parameters.enable_stamped_cmd_vel` in
[`nav2_controller_server.yaml`](../../open_mower/params/nav2_controller_server.yaml), which this tree does
not set, not of the nodes at either end: the coupling is written on
[the parameter-surface page](../../open_mower/params/README.md).
`/joy_vel` is **not** a mux input. Instead the supervisor re-injects it downstream:

```cpp
void joyVelReceived(const geometry_msgs::Twist::ConstPtr &joy_vel) {
  joy_vel_time = ros::Time::now();
  if (currentBehavior && currentBehavior->redirect_joystick()) { … cmd_vel_pub.publish(…); }
}
```
([`mower_logic.cpp:928-941`](../../mower_logic/src/mower_logic/mower_logic.cpp#L928))

So a phone command and an autonomous command are **not arbitrated by the mux's priority numbers**; they are
arbitrated by one boolean from the current behaviour — `redirect_joystick()`
([`Behavior.h:191`](../../mower_logic/src/mower_logic/behaviors/Behavior.h#L191), *"return true to redirect
joystick speeds to the controller"*). **It is pure virtual, so every behaviour decides for itself — and only two
of the eight implementations say yes:** `ManualBehavior`
([`ManualBehavior.cpp:67`](../../mower_logic/src/mower_logic/behaviors/ManualBehavior.cpp#L67)) and
`AreaRecordingBehavior`
([`AreaRecordingBehavior.cpp:447`](../../mower_logic/src/mower_logic/behaviors/AreaRecordingBehavior.cpp#L447)).
`IdleBehavior` ([`:184`](../../mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp#L184)),
`MowingBehavior` ([`:670`](../../mower_logic/src/mower_logic/behaviors/MowingBehavior.cpp#L670)),
`DockingBehavior` ([`:320`](../../mower_logic/src/mower_logic/behaviors/DockingBehavior.cpp#L320)),
`UndockingBehavior` ([`:195`](../../mower_logic/src/mower_logic/behaviors/UndockingBehavior.cpp#L195)),
`DebugBehavior` ([`:270`](../../mower_logic/src/mower_logic/behaviors/DebugBehavior.cpp#L270)) and
`PerimeterBase` ([`PerimeterDocking.cpp:342`](../../mower_logic/src/mower_logic/behaviors/PerimeterDocking.cpp#L342))
all return **false**. The state list
itself is owned by [the behaviours page](../../mower_logic/src/mower_logic/behaviors/README.md); what this page
adds is the consequence: **the app's stick does nothing while the mower is IDLE.** A remote-control test that
starts from idle and sees no motion is not a broken bridge — it is the gate working. Two further consequences
worth stating:

- **Reversal is re-signed in the supervisor**: when `linear.x < 0` the angular component is **negated** before
  republish ([`mower_logic.cpp:932-937`](../../mower_logic/src/mower_logic/mower_logic.cpp#L932)), with the comment
  *"reverse angular speed for more intuitive reverse contol"*. A port that moves this convention changes how the
  app's stick feels.
- **The watchdog is a 10-second age check, not a mux timeout**: while a behaviour is redirecting the joystick,
  `(now - joy_vel_time) > 10` calls `stopMoving("joystick timeout")`
  ([`:699-702`](../../mower_logic/src/mower_logic/mower_logic.cpp#L699)). Compare the mux inputs, whose
  `timeout` keys — one on each entry under `topics:`, `topics.navigation` / `topics.antislip` / `topics.uss` /
  `topics.logic` — are 0.1–0.5 s ([`twist_mux_topics.yaml`](../../open_mower/params/twist_mux_topics.yaml)). **The
  app-driven path therefore holds a command for up to ten seconds after the app stops sending**, which is twenty
  times longer than the most permissive mux input.

## What is *not* here — and that matters for the transport question

The task asks which of the included `xbot_msgs` types are actually served. **None of them are.** All five
includes — `SensorInfo`, `Map`, `SensorDataString`, `SensorDataDouble`, `RobotState`
([`:10-14`](src/xbot_remote.cpp#L10)) — are **dead**: the node declares no publisher, subscriber or service using
any of them. `std_msgs/String` ([`:18`](src/xbot_remote.cpp#L18)) is dead too, and so is
`mqtt/async_client.h` ([`:15`](src/xbot_remote.cpp#L15)) — **no MQTT client is constructed anywhere in this file**,
which settles that question from the code rather than leaving it open. Likewise `boost/regex.hpp`
([`:9`](src/xbot_remote.cpp#L9)) and `<filesystem>` ([`:5`](src/xbot_remote.cpp#L5)) are included and never used —
and they are the reason `find_package(Boost)` ([`CMakeLists.txt:17-19`](CMakeLists.txt#L17)) and
`add_compile_options(-std=c++17)` ([`:6`](CMakeLists.txt#L6)) exist at all.

**So the split, as this repo ships it, is:** the websocket carries **only** remote-control `Twist`s; every other
app-facing surface — sensors, state, map, actions — is MQTT, owned by
[`xbot_monitoring`](../xbot_monitoring/README.md) and described in
[the transport page](../../../MQTT.md). Both remote-control transports land on the same topic
(`/joy_vel`), so the app can drive the mower over either. **Which one the shipped app actually uses, and whether
port 9002 is reachable on the robot's network, is an owner/security question this page does not resolve** — it is
answered by the app's source and by `ss -ltn` on the machine, not by these files. What the repository does
establish is that if the websocket is reachable, it is **unauthenticated and plaintext**.

## Two operational hazards in the thread model

- **Any websocket exception kills the process.** The server thread catches
  `websocketpp::exception` and `...` and calls **`exit(1)`**
  ([`:79-85`](src/xbot_remote.cpp#L79)) — from a non-main thread, which terminates the whole node. Combined with
  `respawn="true"` ([`open_mower.launch.py`](../../open_mower/launch/open_mower.launch.py)) that is a restart
  loop, not a degraded service.
- **Shutdown can stall.** The loop is `while (ros::ok()) echo_server.run_one();`
  ([`:76-78`](src/xbot_remote.cpp#L76)) — `run_one()` blocks until an event arrives, and nothing wakes it when ROS
  shuts down, so `main`'s `echo_server.stop()` and `pthread_join`
  ([`:101-104`](src/xbot_remote.cpp#L101)) wait for the next client event. A connected-but-idle app delays the
  exit.
- Raw `pthread_create`/`pthread_join` ([`:96-97, 104`](src/xbot_remote.cpp#L96)) rather than `std::thread`, and a
  leaked `new ros::NodeHandle()` global ([`:27, 91`](src/xbot_remote.cpp#L27)).

## Build and dependency notes

- **`nlohmann/json` is fetched from the internet at build time**, pinned to v3.11.3
  ([`CMakeLists.txt:2,29-30`](CMakeLists.txt#L2)) — the same `FetchContent` route
  [`mower_map` takes](../../mower_map/README.md), and the same consequence: an air-gapped build fails.
- `find_package(websocketpp REQUIRED)` ([`:21`](CMakeLists.txt#L21)) expects a distro-provided CMake config;
  `package.xml` declares `libwebsocketpp-dev` as a **build_depend only**
  ([`package.xml:14`](package.xml#L14)) — there is no `exec_depend`, which is defensible for a header-only
  library but means nothing checks its presence at runtime.
- `package.xml` declares **no Boost dependency** even though the build calls `find_package(Boost)`; since the only
  Boost header used is an unused `#include`, the dependency is real in the build graph and fictional in the
  manifest.

## ROS 2

- **The node ports almost unchanged** — `websocketpp` is not a ROS dependency, and the ROS side is one
  `advertise<Twist>` plus a spin. That is the point worth flagging: **the plaintext, unauthenticated listener ports
  too**, and a ROS 2 migration is the natural moment to put TLS or a token in front of it.
- `FetchContent` for `nlohmann_json` is the same decision to revisit in a colcon/`rosdep` world.
- The `exit(1)`-in-a-thread pattern and the blocking `run_one()` shutdown are both easy to fix while porting and
  both change behaviour, so they belong in the port's test list rather than being silently improved.
