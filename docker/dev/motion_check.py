#!/usr/bin/env python3
"""motion_check.py - measure the topics a mowing command actually moves.

Run INSIDE the sim container (it uses rospy, which is in the image; nothing else is
needed - stdlib + rospy only).

    python3 motion_check.py --duration 60 --topic /joy_vel --topic /cmd_vel

One line per topic, exit 0 only if every topic met its own expectation.

Why expectations are PER TOPIC and not one shared number: /joy_vel is what the
joystick bridge publishes and /cmd_vel is what the twist mux outputs. The mux
reshapes that stream - its own rate, its own zeroing between commands - so a single
"expected samples" figure copied across both topics is wrong the moment it is
applied to the second one (M1.1 review minor 14). Each topic gets its own floor and
its own peak, and a topic with no expectation is REPORTED but not judged.

What is real and what is a sim constant (task-85): the numbers printed here are
measured on the wire. Whether a nonzero /cmd_vel is meaningful depends on the sim -
OM_ENABLE_MOWER=False means the blade is not modelled, and the sim's pose is dead
reckoning, not GPS. Those are properties of the harness, and the README says which
readings to trust.
"""
import argparse
import math
import sys
import time


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--topic", action="append", default=[],
                    help="repeatable: TOPIC or TOPIC=FLOOR, where FLOOR is that "
                         "topic's own minimum sample count (0 = report only, do "
                         "not judge). Per-topic because the mux reshapes /cmd_vel "
                         "and teleop may not publish /joy_vel at all.")
    ap.add_argument("--min-samples", type=int, default=1,
                    help="default floor for topics given without =FLOOR")
    ap.add_argument("--expect-peak", type=float, default=None,
                    help="if set, every topic's peak must match it (use only when"
                         " the same command drives every topic)")
    ap.add_argument("--peak-tol", type=float, default=0.05)
    ap.add_argument("--quiet", action="store_true")
    args = ap.parse_args()

    if not args.topic:
        print("motion_check: no --topic given", file=sys.stderr)
        return 2

    # topic -> floor
    wanted = {}
    for spec in args.topic:
        if "=" in spec:
            name, floor = spec.rsplit("=", 1)
            wanted[name] = int(floor)
        else:
            wanted[spec] = args.min_samples

    import rospy
    from geometry_msgs.msg import Twist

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
    while time.time() < deadline and not rospy.is_shutdown():
        time.sleep(0.5)

    failed = []
    for t, floor in wanted.items():
        reasons = []
        if floor and counts[t] < floor:
            reasons.append("samples %d < floor %d" % (counts[t], floor))
        if args.expect_peak is not None and abs(peaks[t] - args.expect_peak) > args.peak_tol:
            reasons.append("peak %.3f != expected %.3f (+-%.3f)"
                           % (peaks[t], args.expect_peak, args.peak_tol))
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
