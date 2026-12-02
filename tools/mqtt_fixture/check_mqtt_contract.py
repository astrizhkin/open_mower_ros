#!/usr/bin/env python3
"""M0.1 - check the running product's MQTT seam against contract.json.

One command, one yes/no:

    python3 check_mqtt_contract.py --host "$OM_MQTT_HOSTNAME" --port "$OM_MQTT_PORT"

Exit codes (the team's harness contract, so a caller can tell "no" from "couldn't ask"):
    0  the contract holds for everything this run could observe
    1  the contract does not hold - a family is missing, a topic looks renamed, a pinned
       key is absent from the wire, or a payload did not decode
    4  could not reach the broker to ask - nothing was measured, so nothing is contradicted
    2  bad invocation: the contract file is unreadable or the arguments are impossible

What this tool is NOT: it is a passive listener. Inbound topics (actionJson, action,
teleop, the deprecated and dead ones) cannot be seen by a listener, so they are reported
as pinned-not-observed and never counted as missing. The producer's own behaviour on
those topics is pinned in contract.json with a source of 'observed' only where a probe
against a running product proved it.

Stdlib only, same constraint as botctrl: no paho, no pip. The MQTT client is botctrl's
(mqtt_client.py); the BSON codec is bson_codec.py.
"""

import argparse
import difflib
import json
import os
import re
import sys
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bson_codec import BsonError, decode, key_paths  # noqa: E402
from mqtt_client import (MqttClient, MqttError, messages_with_qos,  # noqa: E402
                         normalize_prefix)

EXIT_OK = 0
EXIT_NO = 1
EXIT_USAGE = 2
EXIT_UNREACHABLE = 4

# A topic that matches no pinned family but is close to one is reported as a rename,
# because that is the failure this fixture exists to catch: xbot_monitoring builds MQTT
# topic names from ROS topic and sensor names, so a ROS-side rename silently renames
# the seam. "close" is difflib's ratio against the pinned topic (or pattern sample).
RENAME_RATIO = 0.72


def fam_topic(fam):
    return fam.get("topic") or fam.get("topic_pattern", "").lstrip("^$")


def fam_matches(fam, bare):
    if fam.get("topic"):
        return bare == fam["topic"]
    if fam.get("topic_pattern"):
        return re.match(fam["topic_pattern"], bare) is not None
    return False


def nearest_family(bare, families):
    """Best pinned family this unknown topic could be a rename of.

    For a pattern family the id segment is replaced by a fixed token on BOTH sides
    before comparing. Comparing a real id against the pattern's placeholder instead
    buries the signal: 'sensor/om_battery_soc/bson' (a renamed sensor family) scored
    0.62 against 'sensors/X/bson' and would have been reported as an unrelated new
    topic, which is the one rename class this fixture must never miss - the sensor ids
    come from the ROS graph, so a ROS-side rename lands here.
    """
    best, best_ratio = None, 0.0
    for fam in families:
        sample = fam.get("topic")
        candidate = bare
        if sample is None:
            pattern = fam.get("topic_pattern", "").lstrip("^$")
            group_at = pattern.find("(?P<")
            sample = re.sub(r"\(\?P<[^>]+>[^)]*\)", "ID", pattern)
            segs = sample.split("/")
            if group_at >= 0:
                gi = sample[:group_at].count("/")
                cand_segs = bare.split("/")
                if len(cand_segs) == len(segs):
                    cand_segs[gi] = "ID"
                    candidate = "/".join(cand_segs)
        ratio = difflib.SequenceMatcher(None, candidate, sample).ratio()
        if ratio > best_ratio:
            best, best_ratio = fam, ratio
    return best, best_ratio


class Collector(object):
    def __init__(self, contract, prefix):
        self.families = contract["families"]
        self.prefix = prefix
        self.obs = {}          # family name -> dict of observations
        self.unknown = {}      # bare topic -> [qos], [retain], count
        self.sensor_ids = set()
        self.sensor_info_ids = set()

    def _slot(self, fam):
        return self.obs.setdefault(fam["name"], {
            "count": 0, "live": 0, "retained": 0, "qos": set(), "retain": set(),
            "keys": set(), "types": {}, "errors": [], "topics": set(), "decodes": 0})

    def add(self, topic, payload, retain, qos):
        bare = topic[len(self.prefix):] if self.prefix and topic.startswith(self.prefix) else topic
        for fam in self.families:
            if fam_matches(fam, bare):
                slot = self._slot(fam)
                slot["count"] += 1
                slot["live" if not retain else "retained"] += 1
                slot["qos"].add(qos)
                slot["retain"].add(1 if retain else 0)
                slot["topics"].add(bare)
                if fam.get("direction") != "outbound":
                    continue
                if fam.get("encoding") != "bson":
                    continue
                try:
                    obj = decode(payload)
                except BsonError as exc:
                    if len(slot["errors"]) < 5:
                        slot["errors"].append("BSON decode failed: %s" % exc)
                    continue
                slot["decodes"] += 1
                slot["keys"] |= key_paths(obj)
                m = re.match(fam.get("topic_pattern", "") or "", bare)
                if m and "id" in (m.groupdict() or {}):
                    self.sensor_ids.add(m.group("id"))
                if fam["name"] == "sensor_infos":
                    for entry in (obj.get("d") or []):
                        if isinstance(entry, dict) and "sensor_id" in entry:
                            self.sensor_info_ids.add(entry["sensor_id"])
                return
        # Not any pinned family. Inbound names are only ever published by the app, so an
        # unknown topic that looks inbound is not evidence of anything; everything else
        # is a candidate rename or an undeclared new topic.
        rec = self.unknown.setdefault(bare, {"count": 0, "qos": set(), "retain": set()})
        rec["count"] += 1
        rec["qos"].add(qos)
        rec["retain"].add(1 if retain else 0)


def main():
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--host", default=os.environ.get("OM_MQTT_HOSTNAME", "127.0.0.1"))
    ap.add_argument("--port", type=int, default=int(os.environ.get("OM_MQTT_PORT", "1883")))
    ap.add_argument("--prefix", default=os.environ.get("OM_MQTT_TOPIC_PREFIX", ""))
    ap.add_argument("--duration", type=float, default=20.0,
                    help="seconds to listen; retained snapshots arrive immediately, "
                         "live families need a window")
    ap.add_argument("--contract", default=os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                                       "contract.json"))
    ap.add_argument("--expect-absent", default="",
                    help="comma-separated families the operator states will not appear, each "
                         "optionally with a reason: name:reason. Printed as a declaration, "
                         "never counted as a pass.")
    ap.add_argument("--client-id", default="omqa-m01-mqtt-fixture-check")
    args = ap.parse_args()

    try:
        with open(args.contract) as handle:
            contract = json.load(handle)
    except (OSError, ValueError) as exc:
        print("cannot read contract %s: %s" % (args.contract, exc))
        return EXIT_USAGE

    prefix = normalize_prefix(args.prefix)
    declared = {}
    for item in args.expect_absent.split(","):
        item = item.strip()
        if not item:
            continue
        name, _, reason = item.partition(":")
        declared[name] = reason.strip() or "(no reason given)"

    outbound = [f for f in contract["families"] if f["direction"] == "outbound"]
    inbound = [f for f in contract["families"] if f["direction"] != "outbound"]

    print("== MQTT contract check ==")
    print("  broker   : tcp://%s:%d" % (args.host, args.port))
    print("  prefix   : %r" % args.prefix)
    print("  contract : %s (schema %s, recorded %s, pinned commit %s)"
          % (args.contract, contract.get("schema_version"), contract.get("recorded"),
             str(contract.get("recorded_from", {}).get("branch_commit_pinned", "?"))[:9]))
    print("  window   : %.0fs, subscriber QoS %s"
          % (args.duration, contract.get("observation_method", {}).get("subscriber_qos", 1)))

    try:
        client = MqttClient(args.host, args.port, client_id=args.client_id)
        client.connect()
    except (MqttError, OSError) as exc:
        print("BROKER UNREACHABLE: %s" % exc)
        print("Nothing was asked, so nothing is contradicted. This is not a pass and not a "
              "failure of the contract.")
        return EXIT_UNREACHABLE

    try:
        granted = client.subscribe([prefix + "#"], qos=1)
    except MqttError as exc:
        print("BROKER REFUSED the subscription: %s" % exc)
        client.disconnect()
        return EXIT_UNREACHABLE
    print("  connected, subscribed to %r (granted QoS %d)" % (prefix + "#", granted))

    col = Collector(contract, prefix)
    deadline = time.monotonic() + args.duration
    try:
        for topic, payload, qos, retain in messages_with_qos(client, deadline):
            col.add(topic, payload, retain, qos)
    except MqttError as exc:
        print("STREAM BROKE mid-window: %s - the readings below are partial." % exc)
        client.disconnect()
        return EXIT_UNREACHABLE
    client.disconnect()

    return report(contract, col, outbound, inbound, declared)


def report(contract, col, outbound, inbound, declared):
    print()
    print("== per family ==")
    missing, renamed, keydev = [], [], []
    present = 0
    for fam in outbound:
        slot = col.obs.get(fam["name"])
        name = fam["name"]
        how = "source=%s" % fam.get("source", "?")
        if slot is None or slot["count"] == 0:
            if name in declared:
                print("  %-14s NOT SEEN - declared absent: %s   %s" % (name, declared[name], how))
                continue
            print("  %-14s NOT SEEN   pinned retain=%s qos=%s   %s"
                  % (name, fam.get("retain"), fam.get("qos"), how))
            missing.append((name, "not seen"))
            continue
        present += 1
        kinds = []
        if slot["retained"]:
            kinds.append("retained")
        if slot["live"]:
            kinds.append("live")
        print("  %-14s seen %d msg (%s)   qos on wire=%s pinned qos=%s   retain on wire=%s "
              "pinned retain=%s   %s"
              % (name, slot["count"], "+".join(kinds), sorted(slot["qos"]), fam.get("qos"),
                 sorted(slot["retain"]), fam.get("retain"), how))
        if slot["errors"]:
            for err in slot["errors"]:
                keydev.append((name, err))
        if slot["decodes"] == 0:
            keydev.append((name, "no payload in this window decoded, so the key set is "
                                  "unverified - not a pass"))
            continue
        pinned = set(fam.get("keys", []))
        gone = sorted(pinned - slot["keys"])
        extra = sorted(slot["keys"] - pinned)
        if gone:
            keydev.append((name, "keys missing from the wire: %s" % ", ".join(gone)))
        if extra:
            keydev.append((name, "keys on the wire that the contract does not pin: %s"
                           % ", ".join(extra)))
        if fam.get("retain") is not None and slot["retain"] and \
                (1 if fam["retain"] else 0) not in slot["retain"]:
            keydev.append((name, "retain on the wire is %s, contract says retain=%s"
                           % (sorted(slot["retain"]), fam["retain"])))
        if slot["qos"] and fam.get("qos") is not None and fam["qos"] not in slot["qos"]:
            keydev.append((name, "wire QoS %s does not include the pinned QoS %s (see the "
                                 "subscriber-QoS caveat in contract.json)"
                           % (sorted(slot["qos"]), fam["qos"])))

    if col.sensor_ids or col.sensor_info_ids:
        orphan = sorted(col.sensor_ids - col.sensor_info_ids)
        unlisted = sorted(col.sensor_info_ids - col.sensor_ids)
        print("  sensors cross-check: %d ids on the wire, %d in sensor_infos; "
              "topics without info: %s; info without topics: %s"
              % (len(col.sensor_ids), len(col.sensor_info_ids),
                 orphan or "none", unlisted or "none"))
        for oid in orphan:
            keydev.append(("sensors/<id>", "topic sensors/%s/bson has no entry in sensor_infos" % oid))

    for bare, rec in sorted(col.unknown.items()):
        fam, ratio = nearest_family(bare, contract["families"])
        if fam is not None and ratio >= RENAME_RATIO:
            print("  %-14s UNKNOWN topic %r (qos=%s retain=%s) - %.2f similar to pinned %r: "
                  "possible rename"
                  % ("?", bare, sorted(rec["qos"]), sorted(rec["retain"]), ratio,
                     fam_topic(fam)))
            renamed.append((bare, fam["name"]))
        else:
            print("  %-14s UNKNOWN topic %r (qos=%s retain=%s) - matches no pinned family"
                  % ("?", bare, sorted(rec["qos"]), sorted(rec["retain"])))
            missing.append((bare, "undeclared topic"))

    print()
    print("== inbound (a passive listener cannot see these; they are pinned, not observed) ==")
    for fam in inbound:
        flags = []
        if fam.get("dead"):
            flags.append("DEAD - subscribed, handled by nothing")
        if fam.get("deprecated"):
            flags.append("deprecated")
        print("  %-12s %-12s qos=%s source=%s %s"
              % (fam["name"], fam.get("topic", ""), fam.get("qos"), fam.get("source", "?"),
                 " ".join(flags)))

    print()
    print("VERDICT %d topic families present, %d renamed, %d missing"
          % (present, len(renamed), len(missing)))
    if keydev:
        print("KEY DEVIATIONS %d" % len(keydev))
        for name, msg in keydev:
            print("  %-14s %s" % (name, msg))
    if declared:
        print("operator-declared absent: %s"
              % "; ".join("%s (%s)" % (k, declared[k]) for k in sorted(declared)))

    if renamed or missing or keydev:
        print("RESULT: the contract does not hold.")
        return EXIT_NO
    print("RESULT: the contract holds for everything this run could observe.")
    return EXIT_OK


if __name__ == "__main__":
    sys.exit(main())
