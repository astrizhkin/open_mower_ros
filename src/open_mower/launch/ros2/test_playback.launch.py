"""`launch/test_playback.launch` — transcribed.

`rosbag play` is `rosbag2 play` in ROS 2 and its CLI differs; the per-topic remaps the ROS 1
file passes as positional arguments are carried as arguments rather than re-invented, and
the `--clock` behaviour is `--use-sim-time` on the player plus `use_sim_time` on the graph.
"""
import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from om_env import RVIZ_DIR


def generate_launch_description():
    bagfile = LaunchConfiguration("bagfile")
    return LaunchDescription([
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("s", default_value="0"),
        DeclareLaunchArgument("r", default_value="1"),
        DeclareLaunchArgument("rqt_reconfigure", default_value="False"),
        Node(
            package="rosbag2_cli", executable="rosbag2", name="player", output="log",
            arguments=["play", "--use-sim-time", LaunchConfiguration("bagfile"),
                       "-s", LaunchConfiguration("s"), "-r", LaunchConfiguration("r"),
                       "--remap", "/tf:=/tf_null",
                       "/xbot_positioning/odom_3d_out:=/null/xbot_positioning/odom_3d_out",
                       "/xbot_positioning/odom_2d_out:=/null/xbot_positioning/odom_2d_out"],
        ),
        Node(package="rviz2", executable="rviz2", name="rviz",
             arguments=["-d", os.path.join(RVIZ_DIR, "playback.rviz")]),
        Node(package="mower_utils", executable="xbot_pose_converter", name="converter1",
             parameters=[{"topic": "/xbot_driver_gps/xb_pose", "frame": "map"}]),
        Node(package="mower_utils", executable="xbot_pose_converter", name="converter2",
             parameters=[{"topic": "/xbot_positioning/xb_pose", "frame": "map"}]),
        Node(package="xbot_monitoring", executable="xbot_monitoring", name="xbot_monitoring",
             output="screen"),
        Node(package="mower_map", executable="mower_map_service", name="map_service",
             output="screen", parameters=[{"map_filename": "map.geojson"}]),
        Node(package="mower_logic", executable="monitoring", name="monitoring",
             output="screen"),
        Node(
            package="xbot_positioning", executable="xbot_positioning",
            name="xbot_positioning_playback", output="screen",
            remappings=[("imu_in", "/imu/data_raw"), ("twist_in", "/mower/measured_vel"),
                        ("xb_pose_in", "xbot_driver_gps/xb_pose"),
                        ("xb_pose_out", "playback_pose")],
            parameters=[{"max_gps_accuracy": 0.2, "skip_gyro_calibration": True,
                         "gyro_offset": 0.01}],
        ),
        Node(package="rqt_reconfigure", executable="rqt_reconfigure",
             name="rqt_reconfigure",
             parameters=[{"_node_name": "rqt_reconfigure"}]),
    ])
