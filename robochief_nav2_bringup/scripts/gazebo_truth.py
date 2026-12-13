#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""map->odom from Gazebo ground truth, so map->base_link = the robot's true pose (map = Gazebo world).
The sim's stand-in for Vicon: the omni wheels slip in Gazebo (anisotropic friction), and the wheel
odometry drifts by metres over a few runs, more than AMCL recovers from.
Reads /odom_gt (p3d plugin in robochief.gazebo.xacro). The true pose is paired with the odometry of the
SAME stamp: paired with the newest one, a message late by d on a busy PC put the robot speed * d off
(0.5-1 m, and the controller aborted with "tracking error").
"""
import collections
import math
import sys

import rclpy
import tf2_ros
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.duration import Duration

AHEAD = Duration(seconds=0.2)       # map->odom changes slowly: valid a bit longer, as AMCL does it


def compose(a, b):
    """a ∘ b for 2D poses (x, y, yaw)."""
    c, s = math.cos(a[2]), math.sin(a[2])
    return a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], a[2] + b[2]


def inverse(a):
    c, s = math.cos(a[2]), math.sin(a[2])
    return -c * a[0] - s * a[1], s * a[0] - c * a[1], -a[2]


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def main():
    rclpy.init()
    node = rclpy.create_node('gazebo_truth', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    pub = tf2_ros.TransformBroadcaster(node)
    waiting = collections.deque(maxlen=25)      # true poses whose odometry hasn't arrived yet

    def on_truth(m):
        waiting.append(m)
        while waiting:
            stamp = rclpy.time.Time.from_msg(waiting[0].header.stamp)
            try:
                t = buf.lookup_transform('odom', 'base_link', stamp).transform
            except tf2_ros.TransformException:
                return
            p = waiting.popleft().pose.pose
            x, y, th = compose((p.position.x, p.position.y, yaw(p.orientation)),
                               inverse((t.translation.x, t.translation.y, yaw(t.rotation))))
            out = TransformStamped()
            out.header.stamp = (stamp + AHEAD).to_msg()
            out.header.frame_id, out.child_frame_id = 'map', 'odom'
            out.transform.translation.x, out.transform.translation.y = x, y
            out.transform.rotation.z, out.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
            pub.sendTransform(out)

    node.create_subscription(Odometry, '/odom_gt', on_truth, 50)
    rclpy.spin(node)


if __name__ == '__main__':
    a, b = (1.0, 2.0, 0.7), (0.3, -0.4, 1.1)
    r = compose(compose(a, b), inverse(b))
    assert all(abs(u - v) < 1e-9 for u, v in zip(r, a))
    if '--test' not in sys.argv:
        main()
