#!/usr/bin/env python3
# Publishes base_level: a frame that follows base_link (position and heading) but never tilts (no roll, no pitch).
# The 2D scan is cut from the 3D lidar cloud in this frame: on a slope, a cut in base_link would tilt with the body
# and see the floor as a wall. Same use as base_stabilized on real robots.
#   in : odom (Odometry, 3D orientation of base_link)
#   out: tf base_link -> base_level
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


def multiply(a, b):
    """Product of 2 quaternions (x, y, z, w)"""
    ax, ay, az, aw = a
    bx, by, bz, bw = b
    return (aw * bx + ax * bw + ay * bz - az * by,
            aw * by - ax * bz + ay * bw + az * bx,
            aw * bz + ax * by - ay * bx + az * bw,
            aw * bw - ax * bx - ay * by - az * bz)


class LevelFrame(Node):
    def __init__(self):
        super().__init__("go1_level_frame")
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Odometry, "odom", self.on_odom, 10)

    def on_odom(self, msg):
        q = msg.pose.pose.orientation
        body = (q.x, q.y, q.z, q.w)
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        level = (0.0, 0.0, math.sin(yaw / 2), math.cos(yaw / 2))   # same heading, no roll or pitch
        # rotation from base_link to base_level = (body)^-1 * level
        rot = multiply((-body[0], -body[1], -body[2], body[3]), level)
        t = TransformStamped()
        t.header.stamp = msg.header.stamp
        t.header.frame_id = "base_link"
        t.child_frame_id = "base_level"
        t.transform.rotation.x, t.transform.rotation.y, t.transform.rotation.z, t.transform.rotation.w = rot
        self.tf.sendTransform(t)


def main():
    rclpy.init()
    try:
        rclpy.spin(LevelFrame())
    except (KeyboardInterrupt, ExternalShutdownException):
        pass   # Ctrl+C: stop quietly


if __name__ == "__main__":
    main()
