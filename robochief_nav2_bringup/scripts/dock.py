#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Send the robot to the dock: NavigateToPose with the docking behaviour tree (config/docking.xml).
The dock's pose is TF map -> dock (warehouse.launch.py dock:=), or given: at the tag, yaw = the way it faces.

    ros2 run robochief_nav2_bringup dock.py [x y yaw]
"""
import math
import os
import sys

import rclpy
from action_msgs.msg import GoalStatus
from ament_index_python.packages import get_package_share_directory
from nav2_msgs.action import NavigateToPose
from rclpy.action import ActionClient
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('dock')
    g = NavigateToPose.Goal()
    g.behavior_tree = os.path.join(get_package_share_directory('robochief_nav2_bringup'), 'config', 'docking.xml')
    g.pose.header.frame_id = 'map'
    p = g.pose.pose
    if len(sys.argv) == 4:
        x, y, yaw = map(float, sys.argv[1:])
        p.position.x, p.position.y = x, y
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
    else:
        buf = Buffer()
        TransformListener(buf, node)
        while not buf.can_transform('map', 'dock', rclpy.time.Time()):
            node.get_logger().info('waiting for TF map -> dock', throttle_duration_sec=2.0)
            rclpy.spin_once(node, timeout_sec=0.1)
        t = buf.lookup_transform('map', 'dock', rclpy.time.Time()).transform
        p.position.x, p.position.y, p.orientation = t.translation.x, t.translation.y, t.rotation
    client = ActionClient(node, NavigateToPose, 'navigate_to_pose')
    client.wait_for_server()
    send = client.send_goal_async(g)
    rclpy.spin_until_future_complete(node, send)
    if not send.result().accepted:
        sys.exit('goal rejected')
    result = send.result().get_result_async()
    try:
        rclpy.spin_until_future_complete(node, result)
    except KeyboardInterrupt:      # Ctrl-C: stop the robot, too
        rclpy.spin_until_future_complete(node, send.result().cancel_goal_async())
        return
    ok = result.result().status == GoalStatus.STATUS_SUCCEEDED
    print('docked' if ok else 'docking FAILED')
    sys.exit(0 if ok else 1)


if __name__ == '__main__':
    main()
