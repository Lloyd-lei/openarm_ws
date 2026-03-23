"""
Full simulation playback: fake hardware + ros2_control + motion_player + RViz.

Includes forward_position_controller for realistic controller testing.

Usage:
  ros2 launch openarmx_shadow playback_sim.launch.py \
    motion_file:=/path/to/openarmx_motion.pkl \
    loop:=true speed:=1.0
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    bringup_launch = PathJoinSubstitution([
        FindPackageShare("openarmx_bringup"),
        "launch", "openarm.bimanual.launch.py",
    ])

    return LaunchDescription([
        DeclareLaunchArgument("motion_file", description="Path to openarmx_motion.pkl"),
        DeclareLaunchArgument("loop", default_value="true"),
        DeclareLaunchArgument("speed", default_value="1.0"),

        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup_launch),
            launch_arguments={
                "use_fake_hardware": "true",
                "robot_controller": "forward_position_controller",
            }.items(),
        ),

        TimerAction(
            period=5.0,
            actions=[
                Node(
                    package="openarmx_shadow",
                    executable="motion_player_node",
                    name="motion_player",
                    output="screen",
                    parameters=[{
                        "motion_file": LaunchConfiguration("motion_file"),
                        "loop": LaunchConfiguration("loop"),
                        "speed": LaunchConfiguration("speed"),
                        "publish_controller_cmds": True,
                        "start_delay": 0.0,
                    }],
                ),
            ],
        ),
    ])
