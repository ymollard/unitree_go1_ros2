#!/usr/bin/env python3
# Go1 in Gazebo: makes the legs trot when the robot moves. VISUAL ONLY: hidden wheels carry the body,
# the legs touch nothing. On the real Go1 the firmware walks and this node is not used.
#   in : cmd_vel (Twist)
#   out: joint_trajectory (to the Gazebo JointTrajectoryController), joint_states (for robot_state_publisher)
# Trot: diagonal legs together. A foot on the ground moves backward at the robot speed,
# a foot in the air comes back forward on an arc. Leg angles: inverse kinematics of a 3-joint leg.
import math

import rclpy
from geometry_msgs.msg import Twist
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint

L_THIGH = L_CALF = 0.213   # thigh and calf lengths (m), go1_moke_description
HIP_OFFSET_Y = 0.08        # hip joint -> thigh plane (m)
LEG_HEIGHT = 0.31          # hip joint -> foot center, standing (base_link 0.33 m above the ground)
PERIOD = 0.4               # duration of one step cycle (s)
STEP_HEIGHT = 0.06         # foot raised in the air (m)
LEGS = {                   # name: (hip x, hip y, side, phase offset)
    "FL": (0.1881, 0.04675, 1, 0.0),
    "FR": (0.1881, -0.04675, -1, 0.5),
    "RL": (-0.1881, 0.04675, 1, 0.5),
    "RR": (-0.1881, -0.04675, -1, 0.0),
}


def leg_ik(x, y, z, side):
    """Foot position relative to the hip joint -> (hip, thigh, calf) angles. Calf bends backward."""
    l1 = HIP_OFFSET_Y * side
    L = math.sqrt(max(y * y + z * z - l1 * l1, 1e-6))   # leg length in the thigh plane
    hip = math.atan2(z, y) - math.atan2(-L, l1)
    c = (x * x + L * L - L_THIGH ** 2 - L_CALF ** 2) / (2 * L_THIGH * L_CALF)
    calf = -math.acos(max(-1.0, min(1.0, c)))
    a, b = L_THIGH + L_CALF * math.cos(calf), L_CALF * math.sin(calf)
    thigh = math.atan2(-x, L) - math.atan2(b, a)
    return hip, thigh, calf


class LegAnimation(Node):
    def __init__(self):
        super().__init__("go1_leg_animation")
        self.cmd = Twist()
        self.speed = [0.0, 0.0, 0.0]   # smoothed vx, vy, wz
        self.phase = 0.0
        self.names = [f"{leg}_{j}_joint" for leg in LEGS for j in ("hip", "thigh", "calf")]
        self.create_subscription(Twist, "cmd_vel", self.on_cmd, 10)
        self.traj_pub = self.create_publisher(JointTrajectory, "joint_trajectory", 10)
        self.state_pub = self.create_publisher(JointState, "joint_states", 10)
        self.dt = 0.02
        self.create_timer(self.dt, self.step)

    def on_cmd(self, msg):
        self.cmd = msg

    def step(self):
        # Smooth the command: legs start gently (0.2 s) but stop fast (0.05 s), like the body
        target = (self.cmd.linear.x, self.cmd.linear.y, self.cmd.angular.z)
        self.speed = [s + (t - s) * self.dt / (0.05 if abs(t) < abs(s) else 0.2)
                      for s, t in zip(self.speed, target)]
        vx, vy, wz = self.speed
        moving = abs(vx) + abs(vy) + 0.2 * abs(wz) > 0.02
        if moving:
            self.phase = (self.phase + self.dt / PERIOD) % 1.0

        angles = []
        for hip_x, hip_y, side, offset in LEGS.values():
            # Ground speed under this foot (robot speed + rotation), foot moves the opposite way
            foot_vx, foot_vy = vx - wz * hip_y, vy + wz * hip_x
            stride_x, stride_y = foot_vx * PERIOD / 2, foot_vy * PERIOD / 2
            dx = dy = dz = 0.0
            if moving:
                s = (self.phase + offset) % 1.0
                if s < 0.5:              # on the ground: from front to back
                    k = 0.5 - 2 * s
                else:                    # in the air: from back to front, on an arc
                    u = 2 * s - 1
                    k = u - 0.5
                    dz = STEP_HEIGHT * math.sin(math.pi * u)
                dx, dy = k * stride_x, k * stride_y
            angles += leg_ik(dx, side * HIP_OFFSET_Y + dy, -LEG_HEIGHT + dz, side)

        traj = JointTrajectory(joint_names=self.names)
        point = JointTrajectoryPoint(positions=angles)
        point.time_from_start.nanosec = int(self.dt * 1e9)
        traj.points = [point]
        self.traj_pub.publish(traj)
        state = JointState(name=self.names, position=angles)
        state.header.stamp = self.get_clock().now().to_msg()
        self.state_pub.publish(state)


def main():
    rclpy.init()
    try:
        rclpy.spin(LegAnimation())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C: stop quietly


if __name__ == "__main__":
    main()
