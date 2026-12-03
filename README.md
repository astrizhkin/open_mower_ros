# open_mower_ros

The workspace for the Striga mower: the behaviour machine, the low-level board drivers, the localisation
and planning stack, and the MQTT bridge the phone app talks to. **On this branch (`ros2_dev`, and the
`HW_0.1.X_ROS2` line it feeds) it is a ROS 2 ament/colcon workspace** — most packages are still ROS 1
sources held in the tree as a porting reference and excluded from the build on purpose. The ROS 1
(Noetic) form of this repository lives on the `HW_0.1.X` / `HW_0.1.X_FLAT` lines and is described by the
baseline epic, not here. Build, test and check commands for this branch are in [AGENTS.md](AGENTS.md).

This is a fork of
[ClemensElflein/open_mower_ros](https://github.com/ClemensElflein/open_mower_ros); the license at the
bottom is upstream's and still applies.

**The product is not this repo.** Six checkouts sit side by side under `striga/src/` and the seams between
them are not enforced by any code. Before changing anything that crosses a boundary, read the seam table
below and [MQTT.md](MQTT.md).

```
        phone / browser
              │  MQTT (BSON, port 1883 · 9001 ws)   websocket 9002 (joystick)
              ▼
   ┌─────────────────────────────  this repo: open_mower_ros  ─────────────────────────────┐
   │  OpenMowerApp  ⇄  xbot_monitoring  →  mower_logic  →  move_base_flex / FTCPlanner      │
   │                        │                   │                                          │
   │                        │  ROS topics       │  mower_service/* , /logic_vel             │
   │                        ▼                   ▼                                          │
   │                  monitoring          mower_comms  ⇄ serial/CAN ⇄  ESCs · GPS · sensors│
   │                        │                                                          ▲   │
   │  xbot_driver_gps ── NemaTode (cloned at build time, pinned SHA)                   │   │
   └───────────────────────────────────────────────────────────────────────────────────┼───┘
              ▲                                                          striga_cli tools
              │  stages a Pi OS image → builds this repo into the runtime image
        striga-os_rpi-gen  ·  container_image  (Gitea Actions, arm64 runner)
```

## The six repos and their seams

| Repo | Forge | Seam with this repo | Enforced by |
|---|---|---|---|
| `open_mower_ros` (here) | GitHub | — | ament/colcon at build time on this branch (catkin on the ROS 1 lines); nothing at runtime |
| `OpenMowerApp` | GitHub | **MQTT**, both directions: it subscribes to `actions/bson`, `map/bson`, `map_overlay/bson`, `robot_state/bson`, `sensor_infos/bson`, `parameterState/bson`, `sensors/+/bson` (`OpenMowerApp/lib/io/mqtt_connection.dart:306-312`) and publishes `action` / `actionJson` (`OpenMowerApp/lib/controllers/remote_controller.dart:130,:139`). Live joystick is a websocket to `xbot_remote` on 9002 (`remote_controller.dart:103` → `src/lib/xbot_remote/src/xbot_remote.cpp:69-70`) | **nothing** — see [MQTT.md](MQTT.md) |
| `striga_cli` | Gitea | Out-of-band against the **electronics**, not against ROS: `ros/ ublox/ ebyte-e22/ odrive/ vesc/ sensorboard/`, each with its own `requirements.txt`. `botctrl` (the acceptance harness) is destined to be redistributed here; until then it drives this repo over MQTT and `roslaunch` | nothing |
| `container_image` | Gitea | Builds this repo into the runtime image: a Gitea Action on an arm64 runner checks out a named GitHub ref of this repo and builds `docker/Dockerfile.proxy` | a human pressing `workflow_dispatch` — there is no CI on push |
| `striga-os_rpi-gen` | Gitea | Stages the Raspberry Pi OS image that runs the containers, including the broker and this repo's runtime: `stage-striga/40-striga/files/home_ros/docker-compose.yaml:2-12` (mosquitto 1883/9001), `:37-75` (the ROS container, host network, `env_file: ./striga.env`) | the image build |
| `NemaTode` | GitHub | **Not a module — a build-time dependency.** `src/lib/xbot_driver_gps/CMakeLists.txt:37-44` clones `https://github.com/astrizhkin/NemaTode` at pinned `GIT_TAG 66cc95850cda40b4a29e513ba455848217cc900b` via `ExternalProject_Add`. A clean build therefore needs network access to GitHub, and bumping that SHA is a source change, not a dependency bump | CMake |

Two consequences people get bitten by:

- **A topic name or payload key is a public interface with no compiler behind it.** Renaming
  `robot_state`, `actions`, `sensors/<id>/bson`, `actionJson` or a `robot_state` field breaks the app and
  the test harness silently. [MQTT.md](MQTT.md) lists what each rename costs.
- **The release image is not built here and not built on push.** It is a manual `workflow_dispatch` in
  `container_image` that pins a GitHub ref of this repo. "The pipeline is green" is never available as
  evidence in this project.

## In-tree documentation

Docs live next to the code they describe — there is no `docs/` tree.

| Page | Covers |
|---|---|
| [MQTT.md](MQTT.md) | the broker contract: every topic, encoding, QoS, retain, producer and consumer, and what breaks on a rename |
| [`src/open_mower/README.md`](src/open_mower/README.md) | the launch tree: what starts what, the `OM_*` environment, the two switches, `required="true"` kill semantics |
| [`src/mower_logic/README.md`](src/mower_logic/README.md) | the behaviour machine: states, action ids, the 0.5 s safety supervisor, startup gates, parameters |

The last two pages land from `task/T1.0-teleop-switch` and `task/D-mower_logic-doc`; on a checkout of
`HW_0.1.X_ROS2` alone they are not present yet. The remaining packages are documented one task at a time;
a package without a page has no page yet, which is itself information.

## Running it

ROS Noetic, then a normal catkin workspace:

```bash
rosdep install --from-paths src --ignore-src --default-yes
catkin_make                   # what the release image runs: docker/Dockerfile.proxy:57,:101
source devel/setup.bash       # xbot_driver_gps clones NemaTode during this build
```

Configuration is a wall of `OM_*` environment variables read by the launch files with `$(env …)` and
`$(optenv …)`. The upstream example is **`config/mower_config.sh.example` at the repository root** (it is
also described by `config/mower_config.schema.json`). Note that
`src/open_mower/config/mower_config.sh.example` is a one-line deprecation pointer, not a configuration
file — the upstream instructions that copy *that* path produce an empty config.

In this project the environment lives in `striga-container/striga.env` and the stack runs in a container
(`striga-container/docker-compose.yaml`, host network, `ROS_HOME=/data/ros`). Start it with the launch
file that matches the hardware:

```bash
roslaunch open_mower open_mower.launch                    # real board
OM_HW_SIMULATION=True roslaunch open_mower open_mower.launch   # no hardware needed
```

`$(env …)` **aborts the launch** if the variable is unset, so a missing variable is a hard failure, not a
default. `docker run --env-file` does not strip quotes from values, which produces a different, quieter
failure — see the environment section of [`src/open_mower/README.md`](src/open_mower/README.md).

## Contribution notes

- Build with any IDE that can drive CMake; the workspace is a plain catkin workspace.
- Known upstream rough edge, still true here: if a map has no docking point, the approach to it fails —
  `mower_logic` handles it by falling into `AREA_RECORDING` (`src/mower_logic/src/mower_logic/behaviors/IdleBehavior.cpp:52-57`),
  but the planner is not checked before the attempt starts.

## License

<a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/"><img alt="Creative Commons License" style="border-width:0" src="https://i.creativecommons.org/l/by-nc-sa/4.0/88x31.png" /></a><br />This work is licensed under a <a rel="license" href="http://creativecommons.org/licenses/by-nc-sa/4.0/">Creative Commons Attribution-NonCommercial-ShareAlike 4.0 International License</a>.

Feel free to use the design in your private/educational projects, but don't try to sell the design or
products based on it without getting the upstream author's consent first.
