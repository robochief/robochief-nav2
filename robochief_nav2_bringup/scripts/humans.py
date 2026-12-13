#!/usr/bin/env python3
# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Walking humans for the Gazebo warehouse (warehouse.launch.py).

Each human is an animated Gazebo actor (walk.dae) plus an invisible static collision cylinder.
Actors have no collisions in Gazebo 11, so the CPU lidar can't see them. gpu_ray would, but it
reads -inf on Mesa/Intel here. This node keeps each cylinder on its actor: the actor's pose from
/gazebo/model_states goes back through /gazebo/set_entity_state. (Not computed from the script: Gazebo
moves actors on a spline through the waypoints, up to 1.9 m away from the straight line at constant speed.)
  world(sdf, people) -> sdf with gazebo_ros_state and, if people, the actors and bodies (used by the launch)
  run as a node -> moves the bodies
"""
import itertools
import math

# Walking routes (map = Gazebo world frame), clear of the shelves on robochief_gazebo's map.
# Two points = back and forth, more = a closed loop.
HUMANS = {
    'aisle_walker': [(1.0, -8.5), (1.0, 6.5)],              # the central aisle, end to end
    'crosser': [(-5.5, -3.0), (1.8, -3.0)],                 # across the warehouse
    'left_loop': [(-4.2, -8.5), (-4.2, 2.0), (-3.2, 2.0), (-3.2, -8.5)],
    'rack_walker': [(3.8, -8.5), (3.8, 0.5)],               # between the racks
}
SPEED, TURN_S, RADIUS, STEP = 1.0, 0.6, 0.25, 0.5
FLOOR = 0.033       # m, the warehouse's floor; walk.dae has its origin at the feet


def waypoints(pts):
    """[(t, (x, y), yaw)]: walk at SPEED, turn on the spot for TURN_S at every corner. A waypoint about every
    STEP m keeps Gazebo's spline on the line: with the corners only, people overshot them by up to 1.9 m."""
    loop = [pts[0], pts[1], pts[0]] if len(pts) == 2 else pts + pts[:1]
    out, t = [], 0.0
    for k, (a, b) in enumerate(zip(loop, loop[1:])):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if k:
            t += TURN_S
        d = math.dist(a, b)
        n = max(1, round(d / STEP))
        out += [(t + i / n * d / SPEED, (a[0] + i / n * (b[0] - a[0]), a[1] + i / n * (b[1] - a[1])), yaw)
                for i in range(n + 1)]
        t += d / SPEED
    return out


def world(sdf, people=True):
    actors = ''
    for name, pts in (HUMANS.items() if people else []):
        w = ''.join(f'<waypoint><time>{t:.2f}</time><pose>{p[0]} {p[1]} {FLOOR} 0 0 {y:.3f}</pose></waypoint>'
                    for t, p, y in waypoints(pts))
        actors += (
            f'<actor name="{name}"><skin><filename>walk.dae</filename></skin>'
            f'<animation name="walking"><filename>walk.dae</filename><interpolate_x>true</interpolate_x></animation>'
            f'<script><loop>true</loop><delay_start>0</delay_start><auto_start>true</auto_start>'
            f'<trajectory id="0" type="walking">{w}</trajectory></script></actor>'
            f'<model name="body_{name}"><static>true</static><pose>{pts[0][0]} {pts[0][1]} 0 0 0 0</pose>'
            f'<link name="link"><collision name="c"><pose>0 0 0.9 0 0 0</pose><geometry><cylinder>'
            f'<radius>{RADIUS}</radius><length>1.8</length></cylinder></geometry></collision></link></model>')
    state = ('<plugin name="gazebo_ros_state" filename="libgazebo_ros_state.so">'
             '<ros><namespace>/gazebo</namespace></ros><update_rate>50.0</update_rate></plugin>')
    i = sdf.rindex('</world>')
    return sdf[:i] + actors + state + sdf[i:]


def main():
    import rclpy
    from gazebo_msgs.msg import EntityState, ModelStates
    from gazebo_msgs.srv import SetEntityState
    rclpy.init()
    node = rclpy.create_node('humans')
    cli = node.create_client(SetEntityState, '/gazebo/set_entity_state')
    cli.wait_for_service()

    count = itertools.count()

    def follow(msg):
        if next(count) % 2:         # 25 of the 50 Hz: 4 cm at walking speed, half the CPU
            return
        for name, pose in zip(msg.name, msg.pose):
            if name in HUMANS:
                s = EntityState(name=f'body_{name}', reference_frame='world')
                s.pose.position.x, s.pose.position.y = pose.position.x, pose.position.y
                cli.call_async(SetEntityState.Request(state=s))

    node.create_subscription(ModelStates, '/gazebo/model_states', follow, 1)
    rclpy.spin(node)


if __name__ == '__main__':
    w = waypoints([(0, 0), (2, 0)])
    assert [round(t, 2) for t, _, _ in w] == [0, .5, 1, 1.5, 2, 2.6, 3.1, 3.6, 4.1, 4.6]
    assert w[2][1] == (1.0, 0.0) and w[7][1] == (1.0, 0.0)
    import sys
    if '--test' not in sys.argv:
        main()
