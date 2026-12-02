"""`launch/uss_slowdown_sim.launch` — transcribed.

The ROS 1 header comment explains the two out-of-repo fake publishers; that explanation is
still true and still needed, so it is referenced rather than rewritten. `rosbag play` /
`record` become `rosbag2`; the argument surface (`bagfile`, `start`, `rate`, `duration`,
`out`, `record`, `params_file`, `topics`, `footprint_topic`, the slowdown knobs, `rviz`,
`rqt_reconfigure`, `plotjuggler`) is kept name-for-name.
"""
import os
import sys

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

from om_env import PARAMS_DIR, RVIZ_DIR


def generate_launch_description():
    # robot_state_publisher with no robot_description publishes nothing: the base_link->uss_i
    # TF the costmap layer needs is simply absent, and nothing in this graph fails loudly.
    # The ROS 1 file supplied it via `textfile=` plus a robot_description->robot_model remap;
    # ROS 2 takes the URDF as a string parameter, read at launch-build time — the same idiom
    # `_move_base.launch.py` documents.
    #
    # The path is hardcoded to STRIGA here because the ROS 1 file hardcodes it
    # (`$(find open_mower)/params/hardware_specific/STRIGA/urdf.xml`). `_move_base.launch.py`
    # instead honours OM_BODY and OM_EXT_URDF. That inconsistency is flagged, not silently
    # unified: changing which body a sim graph follows is a behaviour change, not a port.
    urdf = os.path.join(PARAMS_DIR, "hardware_specific", "STRIGA", "urdf.xml")
    if not os.path.exists(urdf):
        sys.stderr.write("[open_mower launch] ERROR URDF not found: %s\n" % urdf)
        raise SystemExit(2)
    with open(urdf, "r", encoding="utf-8") as handle:
        robot_description = handle.read()

    args = [
        DeclareLaunchArgument("bagfile"),
        DeclareLaunchArgument("start", default_value="0"),
        DeclareLaunchArgument("rate", default_value="1"),
        DeclareLaunchArgument("duration", default_value="100000"),
        DeclareLaunchArgument("out", default_value="uss_sim_out"),
        DeclareLaunchArgument("record", default_value="true"),
        DeclareLaunchArgument("params_file",
                              default_value=os.path.join(PARAMS_DIR, "uss_costmap_params.yaml")),
        DeclareLaunchArgument("topics", default_value=(
            "/move_base_flex/exe_path/goal /move_base_flex/FTCPlanner/global_plan "
            "/move_base_flex/GlobalPlanner/plan /tf /mower/uss /mower/measured_vel "
            "/cmd_vel /mower/bumper")),
        DeclareLaunchArgument("footprint_topic",
                              default_value="/uss_costmap/costmap/footprint"),
        DeclareLaunchArgument("ttc_threshold", default_value="0.8"),
        DeclareLaunchArgument("stop_distance", default_value="0.15"),
        DeclareLaunchArgument("min_speed", default_value="0.03"),
        DeclareLaunchArgument("corridor_margin", default_value="0.05"),
        DeclareLaunchArgument("rviz", default_value="true"),
        DeclareLaunchArgument("rqt_reconfigure", default_value="false"),
        DeclareLaunchArgument("plotjuggler", default_value="false"),
    ]
    C = LaunchConfiguration
    ld = LaunchDescription(args)
    ld.add_action(Node(
        package="robot_state_publisher", executable="robot_state_publisher",
        name="rob_st_pub", output="screen",
        remappings=[("joint_states", "different_joint_states")],
        parameters=[{"robot_description": robot_description, "publish_frequency": 5.0}],
    ))
    ld.add_action(Node(package="costmap_2d", executable="costmap_2d_node",
                       name="uss_costmap", output="screen", namespace="costmap",
                       parameters=[C("params_file")]))
    ld.add_action(Node(
        package="mower_comms", executable="uss_slowdown_costmap",
        name="uss_slowdown_costmap", output="screen",
        parameters=[{"ttc_threshold": C("ttc_threshold"), "stop_distance": C("stop_distance"),
                     "min_speed": C("min_speed"), "corridor_margin": C("corridor_margin"),
                     "nav_vel_topic": "/cmd_vel", "footprint_topic": C("footprint_topic")}]))
    ld.add_action(Node(package="rosbag2_cli", executable="rosbag2", name="bag_play",
                       output="screen",
                       arguments=["play", "--use-sim-time", "-s", C("start"), "-r", C("rate"),
                                  "--max-duration", C("duration"), "--bag", C("bagfile"),
                                  "--topics", C("topics")]))
    ld.add_action(Node(package="rosbag2_cli", executable="rosbag2", name="sim_record",
                       output="screen",
                       arguments=["record", "-o", C("out"), "--topics",
                                  "/uss_vel /uss_costmap_ttc /uss_costmap_front_dist "
                                  "/uss_costmap/costmap/costmap "
                                  "/uss_costmap/costmap/footprint "
                                  "/uss_slowdown_costmap/local_footprint /cmd_vel "
                                  "/mower/measured_vel /mower/bumper /mower/uss /tf"]))
    return ld
