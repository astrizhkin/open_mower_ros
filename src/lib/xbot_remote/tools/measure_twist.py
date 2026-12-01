#!/usr/bin/env python3
"""Measure how long a Twist topic held |linear.x| >= a threshold.

Works under both ROS 1 (rospy) and ROS 2 (rclpy) - it is the same measurement on
both sides of the migration, and having two scripts is how the two halves end up
measuring different things.

Exit 0 only if EVERY topic passed. A run that measured nothing exits non-zero:
a green result from an empty topic is the false green this milestone exists to
avoid.

Attribution. Subscribing to a topic name proves only that something on that name
published. Two assertions tie the reading to the frame that was sent:
  --expect-samples N   the count must match what the sender reported it sent
  --expect-peak V      the peak must match the vx that was sent (within --peak-tol)
Without them, any other publisher on /joy_vel - a joystick node, a leftover test
run, a loopback from the other graph - turns the run green.

Usage:
    measure_twist.py --duration 6 --expect-samples 196 --expect-peak 0.3 /joy_vel
"""
import argparse
import sys
import time

TOPICS = []
STAMPS = {}          # topic -> [(monotonic_time, linear.x)]

try:
    import rclpy
    from geometry_msgs.msg import Twist as TwistMsg
    ROS = 2
except ImportError:                                   # ROS 1
    import rospy
    from geometry_msgs.msg import Twist as TwistMsg
    ROS = 1


def make_cb(topic):
    def cb(msg):
        STAMPS.setdefault(topic, []).append((time.monotonic(), msg.linear.x))
    return cb


def longest_window(samples, threshold):
    """Longest contiguous run with |linear.x| >= threshold, in seconds."""
    best, start = 0.0, None
    for t, x in samples:
        if abs(x) >= threshold:
            if start is None:
                start = t
            best = max(best, t - start)
        else:
            start = None
    return best


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=6.0)
    ap.add_argument("--threshold", type=float, default=0.2)
    ap.add_argument("--min-window", type=float, default=2.0)
    ap.add_argument("--expect-samples", type=int, default=None,
                    help="exact sample count the sender reported; mismatch fails")
    ap.add_argument("--expect-samples-file", default=None,
                    help="file containing SENT_FRAMES=<n>, read when the window closes "
                         "(the sender runs concurrently, so the count is not known at start)")
    ap.add_argument("--expect-peak", type=float, default=None,
                    help="the vx that was sent; peak must match within --peak-tol")
    ap.add_argument("--peak-tol", type=float, default=0.01)
    ap.add_argument("--min-samples", type=int, default=1,
                    help="absolute floor on samples, independent of what the sender "
                         "claims it sent - the count tie alone cannot catch a sender "
                         "that truncated and then reported the truncated count")
    ap.add_argument("topics", nargs="+")
    args = ap.parse_args()

    if ROS == 2:
        rclpy.init()
        node = rclpy.create_node("measure_twist")
        subs = [node.create_subscription(TwistMsg, t, make_cb(t), 10) for t in args.topics]
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            rclpy.spin_once(node, timeout_sec=0.1)
        node.destroy_node()
    else:
        rospy.init_node("measure_twist", anonymous=True)
        subs = [rospy.Subscriber(t, TwistMsg, make_cb(t)) for t in args.topics]
        end = time.monotonic() + args.duration
        while time.monotonic() < end:
            time.sleep(0.1)
        for s in subs:
            s.unregister()

    expect_samples = args.expect_samples
    if expect_samples is None and args.expect_samples_file:
        found = False
        try:
            with open(args.expect_samples_file) as f:
                for line in f:
                    if line.startswith("SENT_FRAMES="):
                        expect_samples = int(line.split("=", 1)[1].strip())
                        found = True
        except OSError as e:
            print("could not read %s: %s" % (args.expect_samples_file, e))
        if not found:
            # The file existing is not the sender having reported. A sender that
            # died before printing SENT_FRAMES would otherwise leave the count
            # assertion switched off, and the run would PASS against nothing.
            #
            # Say it out loud: "-1" is a convention, and task-4's harness has to be
            # able to tell "the sender died" from "the measurement came up short".
            # Those are different failures with different fixes.
            print("no SENT_FRAMES line in %s - the sender died before reporting; "
                  "the count assertion cannot be satisfied" % args.expect_samples_file)
            expect_samples = -1

    ok = True
    for t in args.topics:
        samples = STAMPS.get(t, [])
        if not samples:
            print("%-14s : NO SAMPLES - nothing was measured on this topic" % t)
            ok = False
            continue
        peak = max(abs(x) for _, x in samples)
        window = longest_window(samples, args.threshold)
        reasons = []
        if window < args.min_window:
            reasons.append("window %.2fs < %.2fs" % (window, args.min_window))
        if len(samples) < args.min_samples:
            reasons.append("samples %d < floor %d" % (len(samples), args.min_samples))
        if expect_samples is not None and len(samples) != expect_samples:
            # The tie between what was sent and what arrived. Without it, three
            # frames and three hundred read the same.
            #
            # Scope note for task-4: this compares against ONE sender, so it is only
            # meaningful for the topic that sender drives. Add /cmd_vel to the topic
            # list and this assertion becomes wrong for it - the twist mux reshapes
            # the stream (its own rate, its own zeroing), so /cmd_vel needs its own
            # expectation, not this one. Per-topic expectations are the fix; do not
            # just widen the tolerance.
            reasons.append("samples %d != frames sent %d" % (len(samples), expect_samples))
        if args.expect_peak is not None and abs(peak - abs(args.expect_peak)) > args.peak_tol:
            # Attribution: the value has to be the one that was sent, not merely
            # something above the threshold on this topic name.
            reasons.append("peak %.3f != sent vx %.3f (+-%.3f)"
                           % (peak, args.expect_peak, args.peak_tol))
        verdict = "PASS" if not reasons else "FAIL (" + "; ".join(reasons) + ")"
        if reasons:
            ok = False
        print("%-14s : samples=%d peak|linear.x|=%.3f m/s  window>=%.2f m/s = %.2f s  %s"
              % (t, len(samples), peak, args.threshold, window, verdict))
    print("ROS %s, %s" % (ROS, "OK" if ok else "NOT OK"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
