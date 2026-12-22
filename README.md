# Unitree Go1 simulation for ROS 2 Jazzy

Unitree Go1 for **ROS 2 Jazzy** and **Gazebo Harmonic**: a robot model and a simple simulation,
driven by `cmd_vel` like the high-level walking command of the real Go1.

![Go1 moke: up a 20° ramp, U-turn, down the same ramp, U-turn](doc/go1_moke_ramp.webp)

| Package | Content | Real robot |
|---|---|---|
| `go1_moke_description` | URDF/xacro + Unitree meshes, RoboSense RS-16 lidar on the back, camera and IMU frames. No Gazebo plugin. | yes |
| `go1_moke_gazebo` | Simulation: Gazebo plugins, sensors, ROS ↔ Gazebo bridges, leg animation node, test worlds. | no |

## What the (moke) simulation does / does not do

It is meant to test **navigation and missions** (Nav2, multi-robot), not locomotion.

**Does**
- Holonomic motion from `cmd_vel` (forward, sideways, turn) with real physics: gravity, collisions, slopes up to 30° (1 m long) tested.
- Legs trot while the robot moves, stand when it stops (visual only).
- Sensors: 16-beam 3D lidar (`rslidar_points`) + 2D `scan`, RGB camera, IMU, perfect odometry and TF.
- Standard topics by default, or all under `/<namespace>/` for multi-robot setups.

**Does not**
- **No real walking**: four hidden mecanum wheels carry the body but the legs are animated
- No steps or stairs: a 10 cm step blocks the robot.
- No dynamic balance, falls, foot slip, battery, or motor-level control.
- On the real Go1 the Unitree firmware walks: use `go1_moke_description` there, not `go1_moke_gazebo`.

## Install

```bash
cd ~/ros2_ws/src && git clone <repository-url> unitree_go1_ros2
cd ~/ros2_ws && rosdep install --from-paths src --ignore-src -y
colcon build && source install/setup.bash
```

## Run

```bash
# Model only, in RViz (sliders for the joints)
ros2 launch go1_moke_description display.launch.py
# Simulation: Gazebo + RViz, slopes world (options: namespace:=, lidar:=, world:=, gui:=, use_rviz:=, x:= y:= z:= yaw:=)
ros2 launch go1_moke_gazebo go1_sim.launch.py
# Drive it from the keyboard (Shift+J / Shift+L: sideways)
ros2 run teleop_twist_keyboard teleop_twist_keyboard
```

Default world `slopes.sdf`: 1 m long slopes of 15°, 20°, 25°, 30° and 35° at `y:=-4`, `-2`, `0`, `2`, `4` (the robot starts facing the 25° one; it falls on the 35° one). The lidar is off by default (`lidar:=true` to add it). Details: `go1_moke_gazebo/README.md`.

## Topics

| Topic | Type | |
|---|---|---|
| `cmd_vel` | `geometry_msgs/Twist` | in |
| `odom`, `tf`, `tf_static` | `nav_msgs/Odometry`, TF | `odom → base_link → sensors` |
| `rslidar_points`, `scan` | `PointCloud2`, `LaserScan` | lidar (same name as the real `rslidar_sdk` driver) |
| `camera/image_raw`, `camera/camera_info` | `Image`, `CameraInfo` | front camera |
| `imu` | `sensor_msgs/Imu` | |
| `joint_states` | `sensor_msgs/JointState` | animated legs |

## License

BSD-3-Clause, the license of the original Unitree model ([unitree_ros](https://github.com/unitreerobotics/unitree_ros)).
See `LICENSE` and `go1_moke_description/LICENSE.unitree`.
