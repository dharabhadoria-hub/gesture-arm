"""
teleop.launch.py - everything on the ROS side in one command:
Gazebo + arm + controllers (sim.launch.py), udp_bridge, hand_to_arm.

    ros2 launch gesture_arm_control teleop.launch.py
Then start the hand tracker (vision/hand_tracker.py) in its own terminal.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("gesture_arm_description"),
            "launch", "sim.launch.py")),
        launch_arguments={"gui": LaunchConfiguration("gui")}.items(),
    )
    params = os.path.join(get_package_share_directory("gesture_arm_control"),
                          "config", "teleop.yaml")
    bridge = Node(package="gesture_arm_bridge", executable="udp_bridge",
                  output="screen")
    hand_to_arm = Node(package="gesture_arm_control", executable="hand_to_arm",
                       parameters=[params], output="screen")
    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        sim,
        bridge,
        hand_to_arm,
    ])
