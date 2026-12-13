#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Sim kiwi base for one namespaced robot: integrates `cmd_vel` (body vx, vy, wz) through a
first-order lag (tau 0.25 s = the TrajectoryController accel_ff_tau the robots were tuned with;
0.15 made the feedforward overshoot by 0.1 s x speed, 0.5 m at 5 m/s) with acceleration limits, publishes `odom` (world pose, as Vicon would give it)
and TF map->odom->base_link on the namespace's `tf` (remapped from /tf by the launch file).

    ros2 run robochief_nav2_bringup fake_base.py --ros-args -r __ns:=/sim01 -p x:=0.0 -p y:=-3.5
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class FakeBase(Node):
    def __init__(self):
        super().__init__('fake_base')
        p = {k: self.declare_parameter(k, v).value for k, v in
             dict(x=0.0, y=0.0, yaw=0.0, tau=0.25, a_max=4.0, alpha_max=8.0, rate=100.0).items()}
        self.x, self.y, self.yaw = p['x'], p['y'], p['yaw']
        self.tau, self.a_max, self.alpha_max, self.dt = p['tau'], p['a_max'], p['alpha_max'], 1.0 / p['rate']
        self.v = [0.0, 0.0, 0.0]          # world vx, vy, wz
        self.cmd, self.t_cmd = (0.0, 0.0, 0.0), -1e9
        self.pub = self.create_publisher(Odometry, 'odom', 10)
        self.tf = TransformBroadcaster(self)
        self.create_subscription(Twist, 'cmd_vel', self.on_cmd, 10)
        self.create_timer(self.dt, self.step)

    def on_cmd(self, m):
        self.cmd, self.t_cmd = (m.linear.x, m.linear.y, m.angular.z), self.now()

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def step(self):
        dt = self.dt
        bx, by, wz = self.cmd if self.now() - self.t_cmd < 0.5 else (0.0, 0.0, 0.0)   # cmd timeout
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        want = (c * bx - s * by, s * bx + c * by, wz)
        dv = [(w - v) * dt / self.tau for w, v in zip(want, self.v)]
        n = math.hypot(dv[0], dv[1])
        if n > self.a_max * dt:
            dv[0], dv[1] = dv[0] * self.a_max * dt / n, dv[1] * self.a_max * dt / n
        dv[2] = max(-self.alpha_max * dt, min(self.alpha_max * dt, dv[2]))
        self.v = [v + d for v, d in zip(self.v, dv)]
        self.x += self.v[0] * dt
        self.y += self.v[1] * dt
        self.yaw = math.atan2(math.sin(self.yaw + self.v[2] * dt), math.cos(self.yaw + self.v[2] * dt))
        stamp = self.get_clock().now().to_msg()
        qz, qw = math.sin(self.yaw / 2), math.cos(self.yaw / 2)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = stamp, 'map', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = self.x, self.y
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = qz, qw
        c, s = math.cos(self.yaw), math.sin(self.yaw)
        o.twist.twist.linear.x, o.twist.twist.linear.y = c * self.v[0] + s * self.v[1], -s * self.v[0] + c * self.v[1]
        o.twist.twist.angular.z = self.v[2]
        self.pub.publish(o)
        tfs = []
        for parent, child, x, y, z, w in (('map', 'odom', 0.0, 0.0, 0.0, 1.0), ('odom', 'base_link', self.x, self.y, qz, qw)):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = stamp, parent, child
            t.transform.translation.x, t.transform.translation.y = x, y
            t.transform.rotation.z, t.transform.rotation.w = z, w
            tfs.append(t)
        self.tf.sendTransform(tfs)


def main():
    rclpy.init()
    try:
        rclpy.spin(FakeBase())
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()
