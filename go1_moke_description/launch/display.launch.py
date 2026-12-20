#!/usr/bin/env python3
# Show the Go1 in RViz, without Gazebo, with sliders to move the legs.
#   ros2 launch go1_moke_description display.launch.py [lidar:=true|false]

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory("go1_moke_description")
    xacro_file = os.path.join(share, "urdf", "go1.urdf.xacro")

    # URDF built by xacro, with real (movable) leg joints
    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " legs_fixed:=false lidar:=", LaunchConfiguration("lidar")]),
        value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument("lidar", default_value="true", choices=["true", "false"]),
        Node(package="robot_state_publisher", executable="robot_state_publisher",
             parameters=[{"robot_description": robot_description}]),
        Node(package="joint_state_publisher_gui", executable="joint_state_publisher_gui"),
        Node(package="rviz2", executable="rviz2",
             arguments=["-d", os.path.join(share, "rviz", "display.rviz")]),
    ])
