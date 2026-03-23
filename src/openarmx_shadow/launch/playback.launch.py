"""
Standalone motion playback: robot_state_publisher + motion_player + RViz.

No ros2_control or hardware — purely for RViz visualization.

Usage:
  ros2 launch openarmx_shadow playback.launch.py \
    motion_file:=/path/to/openarmx_motion.pkl \
    loop:=true speed:=1.0
"""

import os
import xacro

from ament_index_python.packages import get_package_share_directory

from launch import LaunchDescription, LaunchContext
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _spawn_robot_state_publisher(context: LaunchContext):
    xacro_path = os.path.join(
        get_package_share_directory("openarmx_description"),
        "urdf", "robot", "v10.urdf.xacro",
    )
    robot_desc = xacro.process_file(
        xacro_path,
        mappings={"arm_type": "v10", "bimanual": "true"},
    ).toprettyxml(indent="  ")

    return [
        Node(
            package="robot_state_publisher",
            executable="robot_state_publisher",
            name="robot_state_publisher",
            output="screen",
            parameters=[{"robot_description": robot_desc}],
        )
    ]


def _spawn_rviz(context: LaunchContext):
    rviz_cfg = os.path.join(
        get_package_share_directory("openarmx_description"),
        "rviz", "bimanual.rviz",
    )
    return [
        Node(
            package="rviz2",
            executable="rviz2",
            name="rviz2",
            output="log",
            arguments=["-d", rviz_cfg],
        )
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument("motion_file", description="Path to openarmx_motion.pkl"),
        DeclareLaunchArgument("loop", default_value="true"),
        DeclareLaunchArgument("speed", default_value="1.0"),
        DeclareLaunchArgument("start_delay", default_value="3.0"),

        OpaqueFunction(function=_spawn_robot_state_publisher),
        OpaqueFunction(function=_spawn_rviz),

        Node(
            package="openarmx_shadow",
            executable="motion_player_node",
            name="motion_player",
            output="screen",
            parameters=[{
                "motion_file": LaunchConfiguration("motion_file"),
                "loop": LaunchConfiguration("loop"),
                "speed": LaunchConfiguration("speed"),
                "publish_controller_cmds": False,
                "start_delay": LaunchConfiguration("start_delay"),
            }],
        ),
    ])
