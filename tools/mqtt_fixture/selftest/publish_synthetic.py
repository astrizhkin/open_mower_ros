#!/usr/bin/env python3
"""Negative-control publisher for the M0.1 fixture.

This tool exists so the CHECKER can be observed to fail. A checker that has never been
seen to refuse is a claim, not a checker - and against a live mower a real refusal cannot
be manufactured without breaking the product. So the deviation is manufactured on a
scratch broker, by publishing the pinned families with one deliberate fault:

    --rename robot_state[=new_name]   publish that family under a different topic
    --drop map                        do not publish that family at all
    --extra-key                       add a key the contract does not pin
    --qos 0                           publish a retained family at the wrong QoS

The payloads here are built from contract.json, so this file is a second consumer of the
contract and a check on its shape. It is NOT a source of 'observed' entries: a value this
tool publishes and this fixture decodes proves only that the two agree with each other.
Every 'observed' entry in contract.json came from the running product instead.

Stdlib only. Same MQTT client and BSON codec as the checker.
"""

import argparse
import json
import os
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
from bson_codec import encode  # noqa: E402
from mqtt_client import (MqttClient, normalize_prefix,  # noqa: E402
                         publish_with_qos)

# Sample payloads, one per outbound family, shaped like the product's. Values are
# placeholders; the KEYS come from contract.json so a contract edit changes what is
# published and the checker's verdict follows.
SAMPLE_VALUES = {
    "robot_state": {"battery_percentage": 95, "gps_percentage": 999,
                    "current_action_progress": 0.0, "current_state": "IDLE",
                    "current_sub_state": "", "current_area": 0, "current_path": 0,
                    "current_pose_index": 0, "emergency": 0, "is_charging": 0,
                    "pose": {"x": 1.0, "y": 2.0, "heading": 0.5, "pos_accuracy": 0.1,
                             "heading_accuracy": 1.0, "heading_valid": 1}},
    "actions": [{"action_id": "mower_logic:idle/start_mowing",
                 "action_name": "Start mowing", "enabled": 1}],
    "map": {"docking_pose": {"x": 0.0, "y": 0.0, "heading": 1.0},
            "meta": {"mapWidth": 20.0, "mapHeight": 15.0, "mapCenterX": 1.0, "mapCenterY": 2.0},
            "areas": [{"name": "front", "area_type": 1,
                       "outline": [{"x": 0.0, "y": 0.0}, {"x": 1.0, "y": 0.0}]}]},
    "map_overlay": {"polygons": [{"poly": [{"x": 1.0, "y": 2.0}, {"x": 2.0, "y": 3.0}],
                                 "is_closed": True, "line_width": 0.1, "color": "green"}]},
    "sensor_infos": [{"sensor_id": "om_battery_soc", "sensor_name": "Battery charge",
                      "value_type": "DOUBLE", "value_description": "PERCENT", "unit": "%",
                      "has_min_max": 1, "min_value": 0.0, "max_value": 100.0,
                      "has_critical_low": 1, "lower_critical_value": 20.0,
                      "has_critical_high": 0, "upper_critical_value": 0.0, "e3_key": 1}],
    "sensors/<id>": 95.0,
    "parameterState": {"node": "mower_logic",
                       "config": {"mower_power": 0.75, "sensor_behavior": 1,
                                  "perimeter_dry_run": False, "dock_station_at_home": True}},
    "version": {"version": "synthetic-not-a-product-value"},
}


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default=os.environ.get("OM_MQTT_HOSTNAME", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("OM_MQTT_PORT", "1883")))
    ap.add_argument("--prefix", default=os.environ.get("OM_MQTT_TOPIC_PREFIX", ""))
    ap.add_argument("--contract", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                       "..", "contract.json"))
    ap.add_argument("--rename", default="",
                    help="family name, optionally family=newtopic - publish it elsewhere")
    ap.add_argument("--drop", default="", help="family name - do not publish it at all")
    ap.add_argument("--extra-key", default="", help="family name - add d.contract_fixture_extra")
    ap.add_argument("--qos", type=int, default=-1,
                    help="override the QoS of every publish (a wrong QoS is a deviation)")
    ap.add_argument("--repeat", type=float, default=6.0, help="seconds to keep publishing")
    args = ap.parse_args()

    with open(args.contract) as handle:
        contract = json.load(handle)
    prefix = normalize_prefix(args.prefix)

    rename_to = None
    rename_family = ""
    if args.rename:
        rename_family, _, rename_to = args.rename.partition("=")

    outbound = [f for f in contract["families"] if f["direction"] == "outbound"]
    missing_value = [f["name"] for f in outbound if f["name"] not in SAMPLE_VALUES]
    if missing_value:
        print("PRECONDITION: no sample payload for %s - add one to SAMPLE_VALUES or the "
              "negative control tests nothing." % ", ".join(missing_value))
        return 2

    client = MqttClient(args.host, args.port, client_id="omqa-m01-synthetic-publisher")
    client.connect()
    end = time.monotonic() + args.repeat
    sent = 0
    while time.monotonic() < end:
        for fam in outbound:
            name = fam["name"]
            if name == args.drop:
                continue
            value = SAMPLE_VALUES[name]
            if name == "sensors/<id>":
                topic = prefix + "sensors/om_battery_soc/bson"
            elif name == rename_family:
                topic = prefix + (rename_to or (name + "_renamed") + "/bson")
            else:
                topic = prefix + fam["topic"]
            payload = {"d": value}
            if name == args.extra_key:
                payload["d"]["contract_fixture_extra"] = 1
            qos = args.qos if args.qos >= 0 else fam.get("qos", 0)
            publish_with_qos(client, topic, encode(payload), qos=qos,
                             retain=bool(fam.get("retain")))
            sent += 1
        time.sleep(1.0)
    print("published %d messages over %.0fs (rename=%r drop=%r extra-key=%r qos=%s)"
          % (sent, args.repeat, args.rename, args.drop, args.extra_key, args.qos))
    client.disconnect()
    return 0


if __name__ == "__main__":
    sys.exit(main())
