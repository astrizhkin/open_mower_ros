"""`launch/include/_rosbridge.launch` — the ROS 1 file only includes rosbridge's own
launch file; the ROS 2 equivalent includes the one shipped by `rosbridge_library`."""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource


def generate_launch_description():
    return LaunchDescription([
        IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("rosbridge_server"),
            "launch", "rosbridge_websocket_launch.xml"))),
    ])
