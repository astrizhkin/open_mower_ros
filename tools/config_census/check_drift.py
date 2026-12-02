#!/usr/bin/env python3
"""Diff a live dynamic_reconfigure config against the pinned census fixture.

Stdlib only. ROS is reached through the `rosparam` / `rosnode` command-line tools
via subprocess, not through rospy, so this runs in any environment that has a
running graph - and in --offline mode with no graph at all.

STATUS, stated honestly: the live half of this checker HAS NEVER BEEN RUN AGAINST A
RUNNING GRAPH. It needs a started `mower_logic`, which needs the dev harness
(task-4) merged. What HAS been run is the diff logic, in --offline mode, against a
deliberately mutated copy of the fixture - see README.md. A comparison that has
never been observed to report a difference is a claim, not a test.

Usage:
    python3 check_drift.py --node mower_logic            # live graph required
    python3 check_drift.py --offline live.json           # diff a captured config
    python3 check_drift.py --selftest                    # prove the diff logic fails on drift
"""

import argparse
import json
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
FIXTURE = os.path.join(HERE, "census.json")

# Which .cfg belongs to which node, from the launch tree. A node not listed here is
# not silently skipped - the checker says so.
CFG_TO_NODE = {
    "MowerLogic.cfg": "mower_logic",
    "FTCPlanner.cfg": "move_base/FTCPlanner",
    "RangeSensorLayer.cfg": "move_base/uss_costmap/uss_layer",
    "ContactSensorLayer.cfg": "move_base/local_costmap/contact_layer",
    "ProxemicLayer.cfg": None,      # exported but never loaded - see the social layers page
    "MowerSimulation.cfg": "mower_comms_sim",
    "Hoverboard.cfg": None,         # hoverboard backend cannot start as shipped (task-44)
}


# Programmatic clients of the /mower_logic reconfigure server, verified by reading each
# site. The "no spawner, therefore yaml" inference was wrong precisely because the grep
# that established "no spawner" was scoped to .launch and .py, and every one of these is
# a .cpp - the grep could not have seen them.
PROGRAMMATIC_CLIENTS = {
    "writers (call setConfiguration)": [
        "src/lib/xbot_monitoring/src/xbot_monitoring.cpp:322  - the app's config path",
        "src/mower_comms/src/mower_comms.cpp:976              - if (dirty) setConfiguration(...)",
    ],
    "readers (client + callback, no setConfiguration)": [
        "src/mower_logic/src/monitoring/monitoring.cpp:309",
        "src/mower_comms/src/uss_slowdown.cpp:308",
        "src/mower_comms/src/uss_slowdown_costmap.cpp:434",
    ],
}


def fixture_params(path=FIXTURE):
    d = json.load(open(path))
    return d, d["parameters"]


def live_from_ros(node):
    """Read the live parameter set for one node through rosparam."""
    try:
        out = subprocess.check_output(["rosparam", "list"], text=True, stderr=subprocess.STDOUT)
    except (OSError, subprocess.CalledProcessError) as e:
        sys.exit("cannot reach a ROS graph (rosparam list failed): %s\n"
                 "Use --offline <captured.json> to exercise the diff logic without a graph." % e)
    names = [l.strip() for l in out.splitlines() if l.strip()]
    prefix = "/" + node.strip("/")
    live = {}
    for n in names:
        if not (n == prefix or n.startswith(prefix + "/")):
            continue
        key = n[len(prefix):].lstrip("/")
        if not key:
            continue
        try:
            live[key] = subprocess.check_output(["rosparam", "get", n], text=True).strip()
        except subprocess.CalledProcessError:
            continue
    return live


def coerce(value, ptype):
    if ptype == "bool_t":
        return value.strip().lower() in ("true", "1")
    if ptype == "int_t":
        return int(float(value))
    if ptype == "double_t":
        return float(value)
    return value.strip().strip("'\"")


def diff(fixture_params_list, live):
    """Return (missing, extra, type_drift, value_drift, provenance)."""
    missing, value_drift, provenance = [], [], {"default": 0, "set_at_startup": 0}
    type_drift = []
    seen = set()
    for p in fixture_params_list:
        node = CFG_TO_NODE.get(os.path.basename(p["cfg"]), "?")
        key = p["name"]
        seen.add(key)
        if key not in live:
            missing.append((node, key, p["type"], p["default"]))
            continue
        try:
            want = coerce(p["default"], p["type"])
            got = coerce(live[key], p["type"])
        except ValueError:
            type_drift.append((node, key, p["type"], live[key]))
            continue
        if want != got:
            value_drift.append((node, key, want, got))
            provenance["set_at_startup"] += 1
        else:
            provenance["default"] += 1
    extra = [k for k in live if k not in seen]
    return missing, extra, type_drift, value_drift, provenance


def report(missing, extra, type_drift, value_drift, provenance):
    print("provenance - read this before attributing any difference to yaml:")
    print("  A difference does NOT by itself mean the value came from yaml or launch.")
    print("  No dynamic_reconfigure SPAWNER exists in the launch tree - that part is")
    print("  confirmed - but there are FIVE programmatic clients of /mower_logic, two of")
    print("  which WRITE (see PROGRAMMATIC_CLIENTS in this file).")
    print("  CAPTURE CONDITION MATTERS: these counts are time-dependent. A capture taken")
    print("  before mower_comms has pushed a config differs from one taken after. Record")
    print("  the capture time and whether the app or the board had connected.")
    print("  equal to the .cfg default : %d" % provenance["default"])
    print("  differs from the default  : %d" % provenance["set_at_startup"])
    for label, rows in (("MISSING (in the fixture, not live)", missing),
                        ("EXTRA (live, not in the fixture)", extra),
                        ("TYPE DRIFT", type_drift),
                        ("VALUE DRIFT", value_drift)):
        print("%s: %d" % (label, len(rows)))
        for r in rows[:20]:
            print("   ", r)
    total = len(missing) + len(extra) + len(type_drift) + len(value_drift)
    print("\n%s" % ("0 drift: the reconfigure surface matches the fixture."
                    if total == 0 else "%d differences." % total))
    return total


def selftest_coerce():
    """LEG 0 - positive assertions on coerce() itself.

    WHY THIS LEG EXISTS: the clean control compares the fixture's own defaults against
    themselves, so BOTH sides pass through coerce(). A symmetric bug - returning the
    wrong number, or the right number plus a constant - cancels out and the clean control
    still passes. Only a positive expectation catches that. The limit of a self-comparison
    is stated rather than papered over.
    """
    cases = [
        ("1.5", "double_t", 1.5),
        ("-0.25", "double_t", -0.25),
        ("0", "int_t", 0),
        ("7", "int_t", 7),
        ("True", "bool_t", True),
        ("true", "bool_t", True),
        ("False", "bool_t", False),
        ("false", "bool_t", False),
        ("'direct'", "str_t", "direct"),
    ]
    bad = []
    for raw, ptype, want in cases:
        try:
            got = coerce(raw, ptype)
        except Exception as exc:
            bad.append((raw, ptype, want, "raised %s" % exc))
            continue
        if got != want or type(got) is not type(want):
            bad.append((raw, ptype, want, got))
    if bad:
        print("SELFTEST FAILED: coerce() is wrong on %d case(s):" % len(bad))
        for raw, ptype, want, got in bad:
            print("   coerce(%r, %s) gave %r, expected %r" % (raw, ptype, got, want))
        return False
    print("selftest leg 0 (coerce): %d positive cases correct" % len(cases))
    return True


def selftest():
    """Prove the checker reports drift. It must NOT pass without seeing the injections.

    The mutation targets are taken FROM the fixture, not hard-coded, so this test
    cannot rot when a parameter is renamed - if the fixture changes, the test still
    injects drift against whatever the fixture currently says.
    """
    _, params = fixture_params()
    if not selftest_coerce():
        return 2
    ml = [p for p in params if os.path.basename(p["cfg"]) == "MowerLogic.cfg"]
    if len(ml) < 3:
        print("SELFTEST FAILED: fixture has too few MowerLogic parameters")
        return 2

    # LEG 1 - the clean control. A checker never seen to PASS may be reporting
    # differences for a reason unrelated to drift.
    cm, ce, ct, cv, cprov = diff(ml, {p["name"]: p["default"] for p in ml})
    print("selftest leg 1 (clean control): expects 0 of every difference")
    if (len(cm), len(ce), len(ct), len(cv)) != (0, 0, 0, 0):
        print("SELFTEST FAILED: the clean control reported differences "
              "(missing=%d extra=%d type=%d value=%d) - the comparison itself is broken"
              % (len(cm), len(ce), len(ct), len(cv)))
        return 2
    if cprov["set_at_startup"] != 0 or cprov["default"] != len(ml):
        print("SELFTEST FAILED: clean control provenance is wrong "
              "(default=%d set_at_startup=%d, expected %d/0)"
              % (cprov["default"], cprov["set_at_startup"], len(ml)))
        return 2
    print("  clean control: 0 differences, %d values classed equal to the .cfg default"
          % cprov["default"])

    # LEG 2 - the injected direction.
    live = {p["name"]: p["default"] for p in ml}
    victim_value, victim_missing, _ = ml[0], ml[1], ml[2]
    live[victim_value["name"]] = "9.99"        # value drift
    live.pop(victim_missing["name"], None)     # missing
    live["__injected_extra__"] = "hello"       # extra
    m, e, t, v, prov = diff(ml, live)
    print("selftest leg 2 (injected): 1 value drift (%s), 1 missing (%s), 1 extra"
          % (victim_value["name"], victim_missing["name"]))
    total = report(m, e, t, v, prov)
    if (len(m), len(e), len(t), len(v)) != (1, 1, 0, 1):
        print("SELFTEST FAILED: the diff logic did not see the injected drift "
              "(got missing=%d extra=%d type=%d value=%d)" % (len(m), len(e), len(t), len(v)))
        return 2
    if total == 0:
        print("SELFTEST FAILED: report() returned 0 differences while drift was injected")
        return 2
    print("selftest OK: coerce() is right, the clean control passes, AND injected drift "
          "is detected.")
    return 0


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--node", default="mower_logic")
    ap.add_argument("--offline", metavar="LIVE_JSON")
    ap.add_argument("--selftest", action="store_true")
    ap.add_argument("--cfg", metavar="NAME", help="restrict to one .cfg basename")
    args = ap.parse_args()

    if args.selftest:
        return selftest()

    d, params = fixture_params()
    if args.cfg:
        params = [p for p in params if os.path.basename(p["cfg"]) == args.cfg]
    print("fixture: %s, %d parameters, total in tree %d"
          % (FIXTURE, len(params), d["total_parameters"]))
    if args.offline:
        live = json.load(open(args.offline))
    else:
        live = live_from_ros(args.node)
    m, e, t, v, prov = diff(params, live)
    return 1 if report(m, e, t, v, prov) else 0


if __name__ == "__main__":
    sys.exit(main())
