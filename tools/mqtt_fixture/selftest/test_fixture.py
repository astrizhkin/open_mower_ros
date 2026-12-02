#!/usr/bin/env python3
"""Self-tests for the M0.1 fixture. No broker, no robot, a couple of seconds.

    python3 selftest/test_fixture.py

Three things are checked, and each one is a thing that went wrong on the way here:

1. contract shape - an 'observed' entry must carry when and from what it was observed, a
   'code' entry must not. Without that rule a code-derived key set drifts into looking
   like a captured one, which is the failure this whole task exists to prevent.
2. the BSON codec - run against bytes captured from the product, not only round-tripped
   against our own encoder. A round-trip cannot contradict the encoder it round-trips
   with; the first version of this codec passed that test and failed on every real
   document because BSON's string length includes the terminating null.
3. the extracted MQTT client - compared functionally against botctrl.py when BOTCTRL_PY
   points at one, and loudly NOT compared when it does not.

Exit: 0 all good, 1 something failed, 2 a precondition of the test itself was not met.
"""

import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURE = os.path.dirname(HERE)
sys.path.insert(0, FIXTURE)

from bson_codec import decode, encode, key_paths  # noqa: E402
import mqtt_client  # noqa: E402
import check_mqtt_contract as checker  # noqa: E402

FAILS = []


def ok(label):
    print("  ok    %s" % label)


def fail(label, detail=""):
    print("  FAIL  %s%s" % (label, (": " + detail) if detail else ""))
    FAILS.append(label)


def check_contract_shape():
    path = os.path.join(FIXTURE, "contract.json")
    with open(path) as handle:
        contract = json.load(handle)
    print("== contract.json ==")
    for fam in contract["families"]:
        name = fam["name"]
        source = fam.get("source")
        if source not in ("observed", "code"):
            fail("%s: source must be observed or code, got %r" % (name, source))
            continue
        if source == "observed":
            if not fam.get("observed_at") or not fam.get("observed_from"):
                fail("%s is marked observed but carries no observed_at/observed_from - "
                     "an observation without a date and an instrument is a claim" % name)
            else:
                ok("%s observed, dated %s" % (name, fam["observed_at"]))
        else:
            if fam.get("observed_at"):
                fail("%s is marked code but carries observed_at - the two kinds must not "
                     "be mixed" % name)
            else:
                ok("%s read from code, marked as such" % name)
        if fam["direction"] == "outbound" and not (fam.get("topic") or fam.get("topic_pattern")):
            fail("%s: outbound family with no topic or topic_pattern" % name)
        if fam.get("topic") and fam.get("topic_pattern"):
            fail("%s: both topic and topic_pattern - the matcher would pick one silently" % name)
    counts = {}
    for fam in contract["families"]:
        counts[fam["source"]] = counts.get(fam["source"], 0) + 1
    print("  sources: %s" % counts)


def check_codec():
    print("== bson_codec ==")
    rc = subprocess.call([sys.executable, os.path.join(FIXTURE, "bson_codec.py")],
                         stdout=subprocess.DEVNULL)
    if rc != 0:
        fail("bson_codec.py self-check exited %d (run it directly to see why)" % rc)
    else:
        ok("round-trips, refuses five malformed documents, and decodes three documents "
           "captured from the product")
    # The specific regression: a string whose declared length excludes the terminator.
    bad = (b"\x0c\x00\x00\x00" b"\x02" b"d\x00" b"\x03\x00\x00\x00" b"ab" b"\x00\x00")
    try:
        decode(bad)
        fail("accepted a string whose declared length omits the terminating null")
    except Exception as exc:
        ok("refuses a non-standard string length: %s" % exc)
    if key_paths(decode(encode({"d": {"pose": {"x": 1.0}}}))) != {"d", "d.pose", "d.pose.x"}:
        fail("key_paths does not produce the dotted form contract.json pins")
    else:
        ok("key_paths produces the dotted form the contract pins")


def check_client_provenance():
    print("== mqtt_client provenance ==")
    path = os.environ.get("BOTCTRL_PY", "")
    if not path or not os.path.exists(path):
        print("  NOT COMPARED: BOTCTRL_PY is not set to a botctrl.py, so this run only "
              "proves the extraction is self-consistent. Set BOTCTRL_PY to a checkout of "
              "tools/botctrl/botctrl.py (or striga_cli/ros/botctrl.py) to compare them.")
        return
    import importlib.util
    spec = importlib.util.spec_from_file_location("botctrl", path)
    bot = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(bot)
    pairs = [
        ("encode_connect", lambda m: m.encode_connect("cid", 30, None, None)),
        ("encode_subscribe", lambda m: m.encode_subscribe(["a/#", "b"], 7, qos=1)),
        ("encode_publish", lambda m: m.encode_publish("t/bson", b"\x01\x02", qos=1,
                                                      retain=True, packet_id=7)),
        ("encode_pingreq", lambda m: m.encode_pingreq()),
        ("encode_disconnect", lambda m: m.encode_disconnect()),
        ("normalize_prefix", lambda m: [m.normalize_prefix(p) for p in ("", "x", "y/")]),
    ]
    for name, call in pairs:
        mine, theirs = call(mqtt_client), call(bot)
        if mine != theirs:
            fail("%s differs from botctrl's" % name)
        else:
            ok("%s is byte-identical to botctrl's" % name)
    blob = mqtt_client.encode_publish("robot_state/bson", encode({"d": 1.0}), qos=1,
                                      retain=True, packet_id=9)
    pkt, _consumed = mqtt_client.parse_packet(blob)
    bpkt, _bconsumed = bot.parse_packet(blob)
    if mqtt_client.parse_publish(pkt) != bot.parse_publish(bpkt):
        fail("parse_publish disagrees with botctrl's on the same bytes")
    else:
        ok("parse_publish agrees with botctrl's on the same bytes")
    if mqtt_client.publish_qos(pkt) != (pkt.flags >> 1) & 0x03:
        fail("publish_qos does not read the QoS bits")
    else:
        ok("publish_qos (the fixture's addition) reads the QoS bits botctrl discards")


def check_rename_detection():
    print("== rename detection (the failure this fixture exists for) ==")
    with open(os.path.join(FIXTURE, "contract.json")) as handle:
        contract = json.load(handle)
    cases = [
        ("robot_status/bson", "robot_state"),
        ("robotstate/bson", "robot_state"),
        ("sensor_info/bson", "sensor_infos"),
        ("sensor/om_battery_soc/bson", "sensors/<id>"),
        ("sensors/om_battery_soc/bson2", "sensors/<id>"),
    ]
    for topic, want in cases:
        fam, ratio = checker.nearest_family(topic, contract["families"])
        if fam is None or fam["name"] != want or ratio < checker.RENAME_RATIO:
            fail("a rename to %r would not be reported as %s (best=%s ratio=%.2f)"
                 % (topic, want, fam and fam["name"], ratio))
        else:
            ok("%r -> %s (ratio %.2f)" % (topic, want, ratio))
    fam, ratio = checker.nearest_family("somebody_elses_topic", contract["families"])
    if fam is not None and ratio >= checker.RENAME_RATIO:
        fail("an unrelated topic %r is called a rename of %s at %.2f - the checker would "
             "cry wolf" % ("somebody_elses_topic", fam["name"], ratio))
    else:
        ok("an unrelated topic is not called a rename (best ratio %.2f)" % ratio)


def main():
    check_contract_shape()
    check_codec()
    check_client_provenance()
    check_rename_detection()
    print()
    if FAILS:
        print("RESULT: %d failures" % len(FAILS))
        return 1
    print("RESULT: fixture self-tests pass. This does NOT say the product conforms - "
          "that is check_mqtt_contract.py against a live broker.")
    return 0


if __name__ == "__main__":
    sys.exit(main())
