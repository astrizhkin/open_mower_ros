# tools/mqtt_fixture — the MQTT seam, pinned as data

**Task:** M0.1. **Branch:** `task/M0.1-mqtt-fixture`, cut from `WORKING_BRANCH`.
**What this is:** a machine-checkable pin of the MQTT contract between `open_mower_ros`,
StrigaApp and `striga_cli`, plus a checker that says yes/no against a live broker.
**What this is not:** a fix. Nothing here changes `xbot_monitoring`; where the capture
contradicted the prose docs, the difference is recorded in `contract.json` and reported —
it is not repaired on this branch.

## One command

```bash
python3 tools/mqtt_fixture/check_mqtt_contract.py \
    --host "$OM_MQTT_HOSTNAME" --port "$OM_MQTT_PORT" --prefix "$OM_MQTT_TOPIC_PREFIX"
```

The three variables are the ones `open_mower.launch` feeds `xbot_monitoring`
(`src/open_mower/launch/open_mower.launch:117-120`), so the same command runs against a
real mower. Defaults are `127.0.0.1:1883`, empty prefix. Stdlib only — no paho, no pip —
so it runs in the pip-less dev containers and on the mower.

| exit | meaning |
|---|---|
| **0** | the contract holds for everything this run could observe |
| **1** | the contract deviates: a family missing, a topic that looks renamed, a pinned key absent from the wire, or a payload that did not decode |
| **4** | could not reach the broker to ask — nothing was measured, so nothing is contradicted |
| **2** | bad invocation: unreadable contract, impossible arguments, or a negative-control publisher missing a sample |

A 4 is never a pass and never a failure of the contract. That split is the point: an
unreachable broker and a non-conforming product must not print the same thing.

## Files

| file | what it is |
|---|---|
| `contract.json` | the contract. Every entry carries `source: observed` or `source: code` |
| `check_mqtt_contract.py` | the checker: passive listener, decodes BSON, compares against the pin |
| `mqtt_client.py` | **botctrl's** MQTT 3.1.1 client, extracted by line range from `tools/botctrl/botctrl.py` on `task/T1.1-mqtt-tooling @ 84085c4` — not a second implementation. Three marked additions, each with its reason: `publish_qos`, `messages_with_qos`, `publish_with_qos` |
| `bson_codec.py` | BSON decode + encode, stdlib `struct` |
| `selftest/test_fixture.py` | contract-shape, codec and client-provenance tests. No broker, no robot |
| `selftest/publish_synthetic.py` | the negative-control publisher: it exists so the **checker** can be observed to fail |

## observed vs code — the rule that matters

`source: observed` means the keys, QoS and retain were read off the wire, and the entry
carries `observed_at` and `observed_from`. `source: code` means they were read from the
producer's literals in `xbot_monitoring.cpp` and **were not seen on the wire**. The two
must never be quoted as each other. `selftest/test_fixture.py` fails the build of itself
if an entry mixes the two.

This rule is not decoration. The first version of this fixture reported "observed"
numbers that were really its own synthetic publisher talking to itself, and its decoder
failed on every document the product actually sent because BSON's string length includes
the terminating null and the encoder wrote it without. A round-trip against your own
encoder cannot contradict your own encoder; the codec is now tested against bytes
captured from the product.

**Current state: 14 entries observed, 1 read from code.** The code-only one is
`map_overlay`, and `contract.json` records the three routes tried to make the product
publish it and why none produced a wire message.

## What the capture came from

`xbot_monitoring` is not ported on this branch, so the only producer of this seam that
runs here is the ROS 1 build. The capture ran in `striga-omdebug:latest` using the
image's **baked** build at `b1fc5c8` — no repo bind, because a bind at
`/opt/open_mower_ros` hides the baked tree (TEAM.md §2.1). What makes that usable for
this branch is that the file producing the wire bytes is byte-identical between that
image and the pinned branch commit: `xbot_monitoring.cpp` md5
`4a9f8297ac10cd2f81e42ffb8ca18fb4` in both. The rest of that image is 131 commits behind,
which bounds the **sensor id set** seen, not the topic names or the key sets.

## Running it against a sim stack

```bash
docker network create omqa-m01-net
docker run -d --name omqa-m01-broker --label team-task=M0.1 --network omqa-m01-net \
    eclipse-mosquitto:2 mosquitto -c /mosquitto-no-auth.conf
docker run -d --name omqa-m01-stack --label team-task=M0.1 --network omqa-m01-net \
    --env-file $WS/striga-container/striga.env \
    -e ROS_MASTER_URI=http://127.0.0.1:11311/ -e ROS_IP=127.0.0.1 \
    -e PARAMS_PATH=/data/mower_params -e RECORDINGS_PATH=/tmp/recordings \
    -e ROS_HOME=/tmp/ros -e ROS_LOG_DIR=/tmp/roslog \
    -e OM_HW_SIMULATION=True -e OM_ENABLE_RECORDING=False -e OM_ENABLE_RECORDING_ALL=False \
    -e OM_MQTT_ENABLE=True -e OM_MQTT_HOSTNAME=omqa-m01-broker -e OM_MQTT_PORT=1883 \
    -v $WS/striga-container/mower_params:/data/mower_params:ro \
    -v $WS/striga-container/ros_home:/seed:ro \
    striga-omdebug:latest \
    bash -c 'mkdir -p /tmp/ros && cp /seed/map.geojson /tmp/ros/ && exec roslaunch open_mower open_mower.launch'
# parameterState is only ever the answer to a request; ask it the way the app does:
docker exec omqa-m01-broker mosquitto_pub -h localhost -t actionJson -q 2 -m '{"action":"getParameter"}'
docker run --rm --network omqa-m01-net -v $WS/wt-m01/tools/mqtt_fixture:/fix:ro \
    --entrypoint python3 striga-omdebug:latest /fix/check_mqtt_contract.py \
    --host omqa-m01-broker --port 1883 --duration 20 \
    --expect-absent 'map_overlay:no producer published an overlay in this window'
```

`--expect-absent name:reason` is a **declaration, not a pass**: the family is printed as
declared-absent and excluded from the missing count, and the reason is echoed. Use it only
for a family that legitimately does not appear in this window (a mower with no map, a
`parameterState` nobody asked for, `map_overlay` with no recording running).

## Two hazards this fixture is built around

* **Retained snapshots.** `actions`, `map`, `sensor_infos`, `version`, `parameterState`
  are retained, so a fresh subscriber gets a leftover from an earlier session and the
  family reads as *present* even if the producer is dead. The checker prints
  `retained` / `live` separately for every family. A negative test that drops a retained
  family passes on a broker that has seen it before — that happened while writing these
  tests, and the clean-broker re-run is in the evidence.
* **Subscriber QoS.** Delivery QoS is `min(publisher, subscriber)`. The checker subscribes
  at QoS 1, which separates everything the producer can send (it publishes at 0, or at 1
  when retained — `xbot_monitoring.cpp:97/:99/:111/:113`). A producer that moved to QoS 2
  would read as 1 here. That is stated in `contract.json`, not hidden.

## What the capture contradicted in the prose

Reported, not fixed here. See `contract.json` `notes` fields and
`team/acceptance/M0.1/run.md`:

* `MQTT.md` lists the inbound seam as `actionJson`, `action`, `teleop` and calls `command`
  the dead one. On the wire as this repo ships it, `action` is **live** (probed: the
  product logged it and `AreaRecordingBehavior` received it), and there are **four**
  subscribed-but-unhandled topics: `command`, `/command`, `/teleop` — plus the deprecated
  `/action`, which *is* handled. The deprecated block subscribes three topics and handles
  one.
* Wire keys are not ROS field names in two places: `dockHeading` → `heading`
  (`xbot_monitoring.cpp:664`), ROS `closed` → `is_closed` (`:693`).
* `actions[].enabled`, `sensor_infos[].has_*`, `robot_state[].emergency` and friends are
  **int32 0/1** on the wire, not BSON booleans. The app sees numbers.
* `sensor_infos` listed 15 sensors while only 14 had data topics (`om_rssi` had none) —
  bounded by the producer image, so treat it as a question, not a defect.
