#!/usr/bin/env python3
"""Walking humans for the Gazebo warehouse (warehouse.launch.py).

Each human is an animated Gazebo actor (walk.dae) plus an invisible static collision cylinder.
Actors have no collisions in Gazebo 11, so the CPU lidar can't see them. gpu_ray would, but it
reads -inf on Mesa/Intel here. This node moves each cylinder along the actor's own script, clocked
by sim time, through gazebo_ros_state's /gazebo/set_entity_state.
  world(sdf, people) -> sdf with gazebo_ros_state and, if people, the actors and bodies (used by the launch)
  run as a node -> moves the bodies
"""
import math

# Walking routes (map = Gazebo world frame), clear of the shelves on robochief_gazebo's map.
# Two points = back and forth, more = a closed loop.
HUMANS = {
    'aisle_walker': [(1.0, -8.5), (1.0, 6.5)],              # the central aisle, end to end
    'crosser': [(-5.5, -3.0), (1.8, -3.0)],                 # across the warehouse
    'left_loop': [(-4.2, -8.5), (-4.2, 2.0), (-3.2, 2.0), (-3.2, -8.5)],
    'rack_walker': [(3.8, -8.5), (3.8, 0.5)],               # between the racks
}
SPEED, TURN_S, RADIUS = 1.0, 0.6, 0.25


def waypoints(pts):
    """[(t, (x, y), yaw)]: walk at SPEED, turn on the spot for TURN_S at every corner."""
    loop = [pts[0], pts[1], pts[0]] if len(pts) == 2 else pts + pts[:1]
    out, t = [], 0.0
    for k, (a, b) in enumerate(zip(loop, loop[1:])):
        yaw = math.atan2(b[1] - a[1], b[0] - a[0])
        if k:
            t += TURN_S
        out.append((t, a, yaw))
        t += math.dist(a, b) / SPEED
        out.append((t, b, yaw))
    return out


def pose_at(wps, t):
    """Position and yaw at time t, looping like the actor script (linear between waypoints)."""
    t %= wps[-1][0]
    for (t0, p0, y0), (t1, p1, y1) in zip(wps, wps[1:]):
        if t <= t1:
            f = (t - t0) / (t1 - t0) if t1 > t0 else 1.0
            return p0[0] + f * (p1[0] - p0[0]), p0[1] + f * (p1[1] - p0[1]), y1 if f > 0.5 else y0
    return wps[-1][1][0], wps[-1][1][1], wps[-1][2]


def world(sdf, people=True):
    actors = ''
    for name, pts in (HUMANS.items() if people else []):
        w = ''.join(f'<waypoint><time>{t:.2f}</time><pose>{p[0]} {p[1]} 1.0 0 0 {y:.3f}</pose></waypoint>'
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
    from gazebo_msgs.msg import EntityState
    from gazebo_msgs.srv import SetEntityState
    rclpy.init()
    node = rclpy.create_node('humans', parameter_overrides=[
        rclpy.parameter.Parameter('use_sim_time', value=True)])
    cli = node.create_client(SetEntityState, '/gazebo/set_entity_state')
    cli.wait_for_service()
    wps = {n: waypoints(p) for n, p in HUMANS.items()}

    def tick():
        t = node.get_clock().now().nanoseconds * 1e-9
        for name, w in wps.items():
            x, y, yaw = pose_at(w, t)
            s = EntityState(name=f'body_{name}', reference_frame='world')
            s.pose.position.x, s.pose.position.y = x, y
            s.pose.orientation.z, s.pose.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            cli.call_async(SetEntityState.Request(state=s))

    node.create_timer(0.05, tick)
    rclpy.spin(node)


if __name__ == '__main__':
    w = waypoints([(0, 0), (2, 0)])
    assert [round(t, 2) for t, _, _ in w] == [0, 2, 2.6, 4.6]
    assert pose_at(w, 1.0)[:2] == (1.0, 0.0) and abs(pose_at(w, 3.6)[0] - 1.0) < 1e-9
    assert abs(pose_at(w, 4.6 + 1.0)[0] - 1.0) < 1e-9          # loops
    import sys
    if '--test' not in sys.argv:
        main()
