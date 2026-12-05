"""
sim.launch.py - start Gazebo Classic, spawn the GestureArm, start controllers.

    ros2 launch gesture_arm_description sim.launch.py
    ros2 launch gesture_arm_description sim.launch.py gui:=false   # headless

Order: Gazebo + robot_state_publisher -> spawn robot -> joint_state_broadcaster
-> arm_controller + gripper_controller (each waits for the previous step).
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, IncludeLaunchDescription,
                            RegisterEventHandler)
from launch.event_handlers import OnProcessExit
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

from gesture_arm_description.description import build_robot_description


def generate_launch_description():
    gui = LaunchConfiguration("gui")
    world = LaunchConfiguration("world")

    # built in Python with all XML comments removed - see description.py
    robot_description = ParameterValue(build_robot_description(),
                                       value_type=str)

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory("gazebo_ros"), "launch",
            "gazebo.launch.py")),
        launch_arguments={"gui": gui, "world": world}.items(),
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description,
                     "use_sim_time": True}],
        output="screen",
    )

    spawn = Node(
        package="gazebo_ros",
        executable="spawn_entity.py",
        arguments=["-topic", "robot_description", "-entity", "gesture_arm"],
        output="screen",
    )

    def spawner(name):
        return Node(package="controller_manager", executable="spawner",
                    arguments=[name, "--controller-manager", "/controller_manager"],
                    output="screen")

    jsb = spawner("joint_state_broadcaster")
    arm = spawner("arm_controller")
    gripper = spawner("gripper_controller")

    return LaunchDescription([
        DeclareLaunchArgument("gui", default_value="true"),
        DeclareLaunchArgument("world", default_value=""),
        gazebo,
        rsp,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb,
                                           on_exit=[arm, gripper])),
    ])
