#!/usr/bin/env python3
"""map->odom from Gazebo ground truth, so map->base_link = the robot's true pose (map = Gazebo world).
The sim's stand-in for Vicon: the omni wheels slip in Gazebo (anisotropic friction), and the wheel
odometry drifts by metres over a few runs, more than AMCL recovers from.
Needs gazebo_ros_state publishing /gazebo/model_states (warehouse.launch.py adds it to the world).
    gazebo_truth.py [model name, default robochief]
"""
import math
import sys

import rclpy
import tf2_ros
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import TransformStamped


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
    model = sys.argv[1] if len(sys.argv) > 1 and not sys.argv[1].startswith('--') else 'robochief'
    rclpy.init()
    node = rclpy.create_node('gazebo_truth', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    buf = tf2_ros.Buffer()
    tf2_ros.TransformListener(buf, node)
    pub = tf2_ros.TransformBroadcaster(node)

    def on_states(m):
        if model not in m.name:
            return
        p = m.pose[m.name.index(model)]
        try:
            t = buf.lookup_transform('odom', 'base_link', rclpy.time.Time()).transform
        except tf2_ros.TransformException:
            return
        x, y, th = compose((p.position.x, p.position.y, yaw(p.orientation)),
                           inverse((t.translation.x, t.translation.y, yaw(t.rotation))))
        out = TransformStamped()
        out.header.stamp = node.get_clock().now().to_msg()
        out.header.frame_id, out.child_frame_id = 'map', 'odom'
        out.transform.translation.x, out.transform.translation.y = x, y
        out.transform.rotation.z, out.transform.rotation.w = math.sin(th / 2), math.cos(th / 2)
        pub.sendTransform(out)

    node.create_subscription(ModelStates, '/gazebo/model_states', on_states, 1)
    rclpy.spin(node)


if __name__ == '__main__':
    a, b = (1.0, 2.0, 0.7), (0.3, -0.4, 1.1)
    r = compose(compose(a, b), inverse(b))
    assert all(abs(u - v) < 1e-9 for u, v in zip(r, a))
    if '--test' not in sys.argv:
        main()
