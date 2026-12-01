#!/usr/bin/env python3
"""Measure how long a Twist topic held |linear.x| >= a threshold.

Works under both ROS 1 (rospy) and ROS 2 (rclpy) - it is the same measurement on
both sides of the migration, and having two scripts is how the two halves end up
measuring different things.

Exit 0 only if EVERY topic passed. A run that measured nothing exits non-zero:
a green result from an empty topic is the false green this milestone exists to
avoid.

Usage:
    measure_twist.py --duration 6 /joy_vel /cmd_vel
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

    ok = True
    for t in args.topics:
        samples = STAMPS.get(t, [])
        if not samples:
            print("%-14s : NO SAMPLES - nothing was measured on this topic" % t)
            ok = False
            continue
        peak = max(abs(x) for _, x in samples)
        window = longest_window(samples, args.threshold)
        verdict = "PASS" if window >= args.min_window else "FAIL"
        if window < args.min_window:
            ok = False
        print("%-14s : samples=%d peak|linear.x|=%.3f m/s  window>=%.2f m/s = %.2f s  %s"
              % (t, len(samples), peak, args.threshold, window, verdict))
    print("ROS %s, %s" % (ROS, "OK" if ok else "NOT OK"))
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
