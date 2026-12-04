#!/usr/bin/env python3
"""Manual aid: publish one contact_sensor_layer/msg/Contact every 5 s on /bumper.

The ROS 1 original is kept in the branch history; this is the rclpy form, with the
topic name and the message contents unchanged. It is a poke-the-layer aid, not a
product node: the product's bumper state arrives on /mower/bumper.
"""
import rclpy
from rclpy.node import Node

from contact_sensor_layer.msg import Contact


def main():
    rclpy.init()
    node = Node('contact_sensor_layer_sender')
    pub = node.create_publisher(Contact, '/bumper', 10)

    msg = Contact()
    msg.header.frame_id = 'contact_1'
    msg.is_active = True

    while rclpy.ok():
        msg.header.stamp = node.get_clock().now().to_msg()
        pub.publish(msg)
        node.get_logger().info('published contact %s (active=%s)' % (msg.header.frame_id, msg.is_active))
        rclpy.spin_once(node, timeout_sec=5.0)


if __name__ == '__main__':
    main()
