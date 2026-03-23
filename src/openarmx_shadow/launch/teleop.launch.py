"""
Real-time Quest 3 teleoperation launch.

Starts:
  - robot_state_publisher (bimanual OpenArmX)
  - teleop_node (subscribes to Quest 3 SMPL-X data, runs IK)
  - RViz2

Assumes rosbridge_server is already running for Quest 3 connection.

Usage:
  ros2 launch openarmx_shadow teleop.launch.py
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
        DeclareLaunchArgument(
            "publish_joint_states", default_value="true",
            description="Publish /joint_states for RViz visualization"),

        OpaqueFunction(function=_spawn_robot_state_publisher),
        OpaqueFunction(function=_spawn_rviz),

        Node(
            package="openarmx_shadow",
            executable="teleop_node",
            name="openarmx_teleop",
            output="screen",
            parameters=[{
                "publish_joint_states": LaunchConfiguration("publish_joint_states"),
            }],
        ),
    ])
