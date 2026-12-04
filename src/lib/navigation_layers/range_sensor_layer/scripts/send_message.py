#!/usr/bin/env python3
"""Manual aid: publish one sensor_msgs/msg/Range every 5 s on /sonar.

The ROS 1 original is kept in the branch history; this is the rclpy form, with the
topic name and the message contents unchanged. It is a poke-the-layer aid, not a
product node: the product's US readings come from the US driver on /mower/uss.
"""
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Range


def main():
    rclpy.init()
    node = Node('range_sensor_layer_sender')
    pub = node.create_publisher(Range, '/sonar', 10)

    msg = Range()
    msg.header.frame_id = 'base_link'
    msg.field_of_view = 25 * 3.141592653589793 / 180.0
    msg.min_range = 0.05
    msg.max_range = 100.0
    # sensor_msgs/msg/Range on Jazzy names this ULTRASOUND (=0); INFRARED is 1. The ROS 1
    # original spelled it ULTRASONIC, which is why the port kept that spelling — and it is
    # an AttributeError at runtime, not a compile error, because this is Python.
    msg.radiation_type = Range.ULTRASOUND
    msg.range = 1.0

    while rclpy.ok():
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        node.get_logger().info('published range %.2f m' % msg.range)
        rclpy.spin_once(node, timeout_sec=5.0)


if __name__ == '__main__':
    main()
