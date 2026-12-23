#!/usr/bin/env python3
# Go1 in Gazebo Harmonic. Standard topics by default (/cmd_vel, /odom, /tf...).
#   ros2 launch go1_moke_gazebo go1_sim.launch.py
# Options:
#   robot_name:=go1        Gazebo model name
#   namespace:=            empty = standard topics; <ns> = /<ns>/cmd_vel... (multi-robot)
#   x:=0 y:=0 yaw:=0       spawn pose
#   z:=0                   height of the floor under the robot at spawn (e.g. a mezzanine)
#   lidar:=true|false      RoboSense 16-beam lidar on the back (default: false)
#   lidar_rate:=10         lidar Hz (5 = faster simulation with several robots)
#   wheel_radius:=0.12     hidden wheels: the robot climbs steps a bit lower than this (m)
#   start_gazebo:=true     false = only spawn the robot in an already running Gazebo (multi-robot)
#   world:=<file.sdf>      world started when start_gazebo:=true (default: worlds/slopes.sdf)
#   use_rviz:=true|false
#   gui:=true|false        false = Gazebo without window (server only)
# ROS topics (in /<namespace>/ if given): cmd_vel (in), odom, tf, imu, camera/image_raw,
#   camera/camera_info, rslidar_points (3D), scan (2D, from the 3D cloud), joint_states
# Locomotion: hidden mecanum wheels carry the body; go1_leg_animation.py makes the legs trot (visual).

import os

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch_ros.actions import Node

# Height of base_link when the hidden wheels touch the ground (+ 2 cm margin)
SPAWN_Z = 0.35

# Nodes in a namespace must publish TF in /<namespace>/tf, not in /tf (no effect without namespace)
TF_REMAPS = [("/tf", "tf"), ("/tf_static", "tf_static")]


def launch_setup(context):
    # Read the launch arguments as plain strings
    name = context.launch_configurations["robot_name"]
    ns = context.launch_configurations["namespace"]
    prefix = "/" + ns if ns else ""  # prefix of all topics
    lidar = context.launch_configurations["lidar"]
    start_gazebo = context.launch_configurations["start_gazebo"]
    world = context.launch_configurations["world"]
    use_rviz = context.launch_configurations["use_rviz"]

    share = get_package_share_directory("go1_moke_gazebo")
    actions = []

    # 1. Gazebo
    if start_gazebo == "true":
        gz_launch = os.path.join(get_package_share_directory("ros_gz_sim"), "launch", "gz_sim.launch.py")
        gz_args = "-r " + world
        if context.launch_configurations["gui"] == "false":
            gz_args = "-s " + gz_args
        actions.append(IncludeLaunchDescription(gz_launch, launch_arguments={"gz_args": gz_args}.items()))

    # 2. Robot description (URDF), published by robot_state_publisher
    xacro_file = os.path.join(share, "urdf", "go1_gazebo.urdf.xacro")
    robot_description = xacro.process_file(
        xacro_file, mappings={"namespace": ns, "lidar": lidar, "lidar_rate": context.launch_configurations["lidar_rate"],
                               "legs_fixed": "false", "leg_collisions": "false",
                               "wheel_radius": context.launch_configurations["wheel_radius"]}).toxml()
    actions.append(Node(
        package="robot_state_publisher", executable="robot_state_publisher", namespace=ns,
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        remappings=TF_REMAPS))

    # 3. Put the robot in Gazebo
    actions.append(Node(
        package="ros_gz_sim", executable="create",
        arguments=["-name", name, "-topic", f"{prefix}/robot_description",
                   "-x", context.launch_configurations["x"],
                   "-y", context.launch_configurations["y"],
                   "-z", str(SPAWN_Z + float(context.launch_configurations["z"])),
                   "-Y", context.launch_configurations["yaw"]]))

    # 4. ROS <-> Gazebo bridge.  Format: topic@ROS_type[gz_type (gz->ROS) or ]gz_type (ROS->gz)
    bridges = [
        f"{prefix}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist",
        f"{prefix}/joint_trajectory@trajectory_msgs/msg/JointTrajectory]gz.msgs.JointTrajectory",
        f"{prefix}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry",
        f"{prefix}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V",
        f"{prefix}/imu@sensor_msgs/msg/Imu[gz.msgs.IMU",
        f"{prefix}/camera/image_raw@sensor_msgs/msg/Image[gz.msgs.Image",
        f"{prefix}/camera/camera_info@sensor_msgs/msg/CameraInfo[gz.msgs.CameraInfo",
    ]
    remaps = []
    if lidar == "true":
        bridges.append(f"{prefix}/rslidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked")
        remaps.append((f"{prefix}/rslidar/points", f"{prefix}/rslidar_points"))  # name of rslidar_sdk
    if start_gazebo == "true":
        bridges.append("/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock")
    actions.append(Node(
        package="ros_gz_bridge", executable="parameter_bridge", name=f"{name}_bridge",
        arguments=bridges, remappings=remaps))

    # 5. Leg animation (visual only): cmd_vel -> trot of the legs + joint_states
    actions.append(Node(
        package="go1_moke_gazebo", executable="go1_leg_animation.py", namespace=ns,
        parameters=[{"use_sim_time": True}]))

    # 6. 2D scan for Nav2, made from the 3D lidar cloud (same node on the real robot), cut in base_level:
    #    a frame that follows the robot without tilting (otherwise on a slope the cut sees the floor as a wall)
    if lidar == "true":
        actions.append(Node(
            package="go1_moke_gazebo", executable="go1_level_frame.py", namespace=ns,
            parameters=[{"use_sim_time": True}], remappings=TF_REMAPS))
        actions.append(Node(
            package="pointcloud_to_laserscan", executable="pointcloud_to_laserscan_node",
            namespace=ns,
            parameters=[{
                "use_sim_time": True,
                "target_frame": "base_level",
                "min_height": -0.25,  # keep points from 8 cm above the ground (base_link is at 0.33 m)
                "max_height": 0.3,
                "range_min": 0.4,
                "range_max": 30.0,
            }],
            remappings=[("cloud_in", "rslidar_points"), ("scan", "scan")] + TF_REMAPS))

    # 7. RViz, in the namespace of the robot
    if use_rviz == "true":
        actions.append(Node(
            package="rviz2", executable="rviz2", namespace=ns,
            arguments=["-d", os.path.join(share, "rviz", "go1_sim.rviz")],
            parameters=[{"use_sim_time": True}],
            remappings=TF_REMAPS))

    return actions


def generate_launch_description():
    default_world = os.path.join(get_package_share_directory("go1_moke_gazebo"), "worlds", "slopes.sdf")
    return LaunchDescription([
        DeclareLaunchArgument("robot_name", default_value="go1"),
        DeclareLaunchArgument("namespace", default_value=""),
        DeclareLaunchArgument("x", default_value="0.0"),
        DeclareLaunchArgument("y", default_value="0.0"),
        DeclareLaunchArgument("yaw", default_value="0.0"),
        DeclareLaunchArgument("z", default_value="0.0"),
        DeclareLaunchArgument("lidar", default_value="false", choices=["true", "false"]),
        DeclareLaunchArgument("lidar_rate", default_value="10"),
        DeclareLaunchArgument("wheel_radius", default_value="0.12"),
        DeclareLaunchArgument("start_gazebo", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("world", default_value=default_world),
        DeclareLaunchArgument("gui", default_value="true", choices=["true", "false"]),
        DeclareLaunchArgument("use_rviz", default_value="true", choices=["true", "false"]),
        OpaqueFunction(function=launch_setup),
    ])
