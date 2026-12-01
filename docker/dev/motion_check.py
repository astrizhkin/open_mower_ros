#!/usr/bin/env python3
"""motion_check.py - measure the topics a mowing command actually moves.

Run in a container that shares the sim container's network namespace (smoke.sh
starts it with `docker run --network container:<sim>`), so rospy and the geometry
messages come from the image and nothing needs installing.

    python3 motion_check.py --duration 60 --topic '/cmd_vel=10:0.05' --topic '/joy_vel=0'

One line per topic, exit 0 only if every judged topic met its own expectation.

Exit codes:
    0  every judged topic met its expectation
    1  a topic was measured and did not meet it
    4  no measurement was possible (the ROS master could not be reached, or the
       node was shut down mid-window). A count of zero from a tool that never
       subscribed is not a "no" - it is the absence of an answer.

Why expectations are PER TOPIC and not one shared number: /joy_vel is what the
joystick bridge publishes and /cmd_vel is what the twist mux outputs. The mux
reshapes that stream - its own rate, its own zeroing between commands - so a single
"expected samples" figure copied across both topics is wrong the moment it is
applied to the second one (M1.1 review minor 14). Each topic gets its own floor and
its own peak, and a topic with no expectation is REPORTED but not judged.

Why a sample COUNT is not enough on its own (T1.3 review finding 1): a floor of ten
samples is met by ten zero Twists, which a stationary mower publishes whether or not
any command was ever sent. The peak is what makes the measurement mean what the test
claims - so a judged topic needs BOTH a count floor and a minimum peak magnitude,
and `TOPIC=10` alone is deliberately not enough to pass.

What is real and what is a sim constant (task-85): the numbers printed here are
measured on the wire. Whether a nonzero /cmd_vel is meaningful depends on the sim -
OM_ENABLE_MOWER=False means the blade is not modelled, and the sim's pose is dead
reckoning, not GPS. Those are properties of the harness, and the README says which
readings to trust.
"""
import argparse
import math
import os
import sys
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--topic", action="append", default=[],
                    help="repeatable: TOPIC or TOPIC=FLOOR[:PEAKMIN]. FLOOR is that "
                         "topic's own minimum sample count (0 = report only, do not "
                         "judge). PEAKMIN is the minimum peak speed magnitude, and a "
                         "judged topic without it is not really judged - ten zero "
                         "Twists pass a bare count.")
    ap.add_argument("--min-samples", type=int, default=1,
                    help="default floor for topics given without =FLOOR")
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    if not args.topic:
        print("motion_check: no --topic given", file=sys.stderr)
        return 2

    # topic -> (sample floor, minimum peak magnitude)
    wanted = {}
    for spec in args.topic:
        if "=" in spec:
            name, rest = spec.rsplit("=", 1)
            if ":" in rest:
                floor_s, peak_s = rest.split(":", 1)
            else:
                floor_s, peak_s = rest, ""
            floor = int(floor_s)
            if peak_s == "":
                if floor > 0:
                    # The docstring says a count alone is not a judgement, so the code
                    # must not grant one (T1.3 review finding 13). smoke.sh always
                    # passes a peak; this is for the next harness that calls the tool
                    # directly and believes its own promise.
                    print("motion_check: topic %r is judged by count only - a judged "
                          "topic needs a peak minimum (TOPIC=%d:PEAKMIN), because ten "
                          "zero Twists pass any count floor" % (name, floor),
                          file=sys.stderr)
                    return 2
                peak = 0.0
            else:
                peak = float(peak_s)
            wanted[name] = (floor, peak)
        else:
            # Same rule for the bare form: judged by the default floor, so it needs a
            # peak. Report-only has to be asked for explicitly with =0.
            print("motion_check: topic %r has no explicit spec - use TOPIC=0 to report "
                  "without judging, or TOPIC=FLOOR:PEAKMIN to judge" % spec,
                  file=sys.stderr)
            return 2

    master = os.environ.get("ROS_MASTER_URI", "http://127.0.0.1:11311")
    import xmlrpc.client
    try:
        # getSystemState, not getTopics: the latter is not in the ROS 1 master API,
        # and calling it fails with 'method "getTopics" is not supported' against a
        # perfectly healthy master (run17). The reachability probe must not be the
        # thing that breaks the measurement it is guarding.
        xmlrpc.client.ServerProxy(master).getSystemState()
    except Exception as exc:
        # Nothing can be measured without the master, and reporting samples=0 FAIL
        # from here would be a verdict about the product that was never observed.
        print("motion_check: cannot reach the ROS master at %s (%s) - no measurement"
              % (master, exc))
        print("motion: NOT MEASURED")
        return 4

    import rospy
    from geometry_msgs.msg import Twist

    # init_node first. Without it the subscriber is anonymous and never registers
    # with the master: no exception, no traceback, and a clean-looking samples=0 for
    # a topic publishing at 20 Hz (run18, reproduced by hand while `rostopic hz` in
    # the same container counted every message).
    rospy.init_node("motion_check", anonymous=True, disable_signals=True)

    counts = {t: 0 for t in wanted}
    peaks = {t: 0.0 for t in wanted}

    def make_cb(topic):
        def cb(msg):
            counts[topic] += 1
            mag = math.hypot(msg.linear.x, msg.linear.y)
            if mag > peaks[topic]:
                peaks[topic] = mag
        return cb

    for t in wanted:
        rospy.Subscriber(t, Twist, make_cb(t), queue_size=50)

    deadline = time.time() + args.duration
    interrupted = False
    while time.time() < deadline:
        if rospy.is_shutdown():
            interrupted = True
            break
        time.sleep(0.5)

    if interrupted:
        # The window was cut short. The partial counts are not a measurement of the
        # window the caller asked for, so they are not judged either way.
        for t, (floor, peak_min) in wanted.items():
            print("%-14s : samples=%d peak=%.3f  NOT MEASURED (window ended early)"
                  % (t, counts[t], peaks[t]))
        print("motion: NOT MEASURED")
        return 4

    failed = []
    for t, (floor, peak_min) in wanted.items():
        reasons = []
        if floor and counts[t] < floor:
            reasons.append("samples %d < floor %d" % (counts[t], floor))
        if peak_min and peaks[t] < peak_min:
            reasons.append("peak %.3f < minimum %.3f (a count alone is met by zeros)"
                           % (peaks[t], peak_min))
        if not floor:
            verdict = "reported, not judged (floor 0)"
        elif reasons:
            verdict = "FAIL (" + "; ".join(reasons) + ")"
        else:
            verdict = "PASS"
        print("%-14s : samples=%d peak=%.3f  %s" % (t, counts[t], peaks[t], verdict))
        if reasons:
            failed.append(t)

    if failed:
        print("motion: NOT OK - %s" % ", ".join(failed))
        return 1
    print("motion: OK")
    return 0


if __name__ == "__main__":
    sys.exit(main())
