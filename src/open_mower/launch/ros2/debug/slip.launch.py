"""`launch/debug/slip.launch` — transcribed."""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    C = LaunchConfiguration
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        Node(package="mower_comms", executable="antislip", name="antislip", output="screen",
             remappings=[("imu_in", "/imu/data_raw"), ("twist_in", "/mower/measured_vel"),
                         ("odom3d_in", "/xbot_positioning/odom_3d_out")]),
        Node(package="rosbag2_cli", executable="rosbag2", name="player", output="log",
             arguments=["play", "--use-sim-time", C("bagfile"), "-s", C("s"), "-r", C("r")]),
    ])
