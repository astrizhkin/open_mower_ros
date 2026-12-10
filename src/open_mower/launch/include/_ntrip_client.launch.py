"""`launch/include/_ntrip_client.launch` in ROS 2 Python launch.

The ROS 1 file declares the NTRIP settings as launch `arg`s whose *defaults* read the
environment (`$(env OM_NTRIP_HOSTNAME)`). Those defaults are hard-required in roslaunch, so
they are `om_env.required` here. The `arg` layer is kept as real launch arguments so a
developer can still override on the command line — the environment stays the default, which
is what the deployed contract needs.
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, SetEnvironmentVariable
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

import os as _os, sys as _sys
_sys.path.insert(0, _os.path.dirname(_os.path.abspath(__file__)))
_sys.path.insert(0, _os.path.dirname(_os.path.dirname(_os.path.abspath(__file__))))
del _os, _sys
import om_env


def generate_launch_description():
    host = om_env.required("OM_NTRIP_HOSTNAME")
    port = om_env.required("OM_NTRIP_PORT")
    mountpoint = om_env.required("OM_NTRIP_ENDPOINT")
    username = om_env.required("OM_NTRIP_USER")
    password = om_env.required("OM_NTRIP_PASSWORD")
    wait = om_env.defaulted("OM_NTRIP_RECONNECT_WAIT_SECONDS", "5")
    attempts = om_env.defaulted("OM_NTRIP_RECONNECT_MAX", "99999")

    return LaunchDescription([
        DeclareLaunchArgument("host", default_value=host),
        DeclareLaunchArgument("port", default_value=port),
        DeclareLaunchArgument("mountpoint", default_value=mountpoint),
        DeclareLaunchArgument("authenticate", default_value="true"),
        DeclareLaunchArgument("username", default_value=username),
        DeclareLaunchArgument("password", default_value=password),
        DeclareLaunchArgument("reconnect_attempt_wait_seconds", default_value=wait),
        DeclareLaunchArgument("reconnect_attempt_max", default_value=attempts),
        DeclareLaunchArgument("ntrip_version", default_value=""),
        DeclareLaunchArgument("ssl", default_value="false"),
        DeclareLaunchArgument("cert", default_value=""),
        DeclareLaunchArgument("key", default_value=""),
        DeclareLaunchArgument("ca_cert", default_value=""),
        DeclareLaunchArgument("debug", default_value="false"),
        DeclareLaunchArgument("rtcm_message_package", default_value="rtcm_msgs"),
        SetEnvironmentVariable("NTRIP_CLIENT_DEBUG", LaunchConfiguration("debug")),
        Node(
            package="ntrip_client", executable="ntrip_ros.py", name="ntrip_client_node",
            namespace="ntrip_client", output="screen", respawn=True, respawn_delay=10.0,
            parameters=[{
                "host": LaunchConfiguration("host"),
                "port": LaunchConfiguration("port"),
                "mountpoint": LaunchConfiguration("mountpoint"),
                "ntrip_version": LaunchConfiguration("ntrip_version"),
                "authenticate": LaunchConfiguration("authenticate"),
                "username": LaunchConfiguration("username"),
                "password": LaunchConfiguration("password"),
                "ssl": LaunchConfiguration("ssl"),
                "cert": LaunchConfiguration("cert"),
                "key": LaunchConfiguration("key"),
                "ca_cert": LaunchConfiguration("ca_cert"),
                "rtcm_frame_id": "odom",
                "nmea_max_length": 82,
                "nmea_min_length": 3,
                "rtcm_message_package": LaunchConfiguration("rtcm_message_package"),
                "reconnect_attempt_max": LaunchConfiguration("reconnect_attempt_max"),
                "reconnect_attempt_wait_seconds": LaunchConfiguration(
                    "reconnect_attempt_wait_seconds"),
                "rtcm_timeout_seconds": 30,
            }],
            remappings=[("ntrip_client/nmea", "/nmea")],
        ),
    ])
