#!/usr/bin/env python3
"""Fake robochief + Vicon + a NavigateToPose client, for comparing nav stacks on the same robot.

Robot: integrates body-frame /cmd_vel (vx, vy, wz) through a first-order lag (tau) with an
acceleration limit, publishes /sim/vicon_pose and TF map->odom->base_link, both `delay` s old
(Vicon latency), /odom. Obstacles: /<name>/vicon_pose per box (vicon_obstacles.py makes them
1 m squares). Then sends the scenario's goals one after the other and prints one JSON line per
goal plus a summary; --log writes the 100 Hz trace (npz) for plots.

    sim_robot.py <scenario> [--log out.npz] [--stack cpp|py]
scenarios: route (open arena, the 2026-12-09 square-to-line route), boxes (static obstacles),
           cross (a box slides onto the path mid-drive and leaves), block (it stays)
"""
import argparse
import json
import math
import threading
import time

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped, TransformStamped, Twist, Vector3Stamped
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry
from rclpy.action import ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor
from rclpy.node import Node
from tf2_ros import TransformBroadcaster

TAU, A_LIM, W_LIM = 0.15, 4.0, 8.0
SCEN = {
    'route': dict(start=(0.0, 0.0, 0.0), goals=[(0, 1), (1, 1), (1, 2), (2, 2), (2, 3), (3, 3), (3, -3), (-6, -3), (-6, 4, 1.57)], boxes={}),
    'boxes': dict(start=(-8.0, 0.0, 0.0), goals=[(8, 0, 0.0), (-8, 2, 3.14)],
                  boxes={'box1': (0.0, 0.0), 'box2': (-3.0, 1.5), 'box3': (3.5, -1.0), 'box4': (3.0, 2.5)}),
    'cross': dict(start=(-8.0, 0.0, 0.0), goals=[(8, 0, 0.0)], boxes={'box1': (0.0, 4.5)},
                  move=('box1', 1.5, (0.0, 0.0), 4.5)),          # at t=1.5 s jump onto the line, leave after 4.5 s
    'block': dict(start=(-8.0, 0.0, 0.0), goals=[(8, 0, 0.0)], boxes={'box1': (0.0, 4.5)},
                  move=('box1', 1.5, (0.0, 0.0), 1e9)),
}


def q(yaw):
    return math.sin(yaw / 2), math.cos(yaw / 2)


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


class Sim(Node):
    def __init__(s, sc, delay):
        super().__init__('sim_robot')
        s.sc, s.delay = sc, delay
        s.x = np.array(sc['start'], float)
        s.v = np.zeros(3)
        s.cmd, s.t_cmd = np.zeros(3), 0.0
        s.boxes = {k: np.array(v, float) for k, v in sc['boxes'].items()}
        s.hist = []            # (t, x, y, yaw) for the delayed publish
        s.log = []             # t, x, y, yaw, vx_w, vy_w, ref_x, ref_y, err
        s.ref, s.err = None, math.nan
        s.t0 = time.time()
        g = ReentrantCallbackGroup()
        s.pv = s.create_publisher(PoseWithCovarianceStamped, '/sim/vicon_pose', 10)
        s.pb = {n: s.create_publisher(PoseWithCovarianceStamped, f'/{n}/vicon_pose', 10) for n in s.boxes}
        s.po = s.create_publisher(Odometry, '/odom', 10)
        s.tf = TransformBroadcaster(s)
        s.create_subscription(Twist, '/cmd_vel', s.on_cmd, 10, callback_group=g)
        s.create_subscription(PoseStamped, '/controller_server/reference', s.on_ref, 10, callback_group=g)
        s.create_subscription(Vector3Stamped, '/wp_follower/tracking_error', s.on_err, 10, callback_group=g)
        s.create_timer(0.01, s.step, callback_group=g)
        s.ac = ActionClient(s, NavigateToPose, 'navigate_to_pose', callback_group=g)

    def on_cmd(s, m):
        s.cmd, s.t_cmd = np.array([m.linear.x, m.linear.y, m.angular.z]), time.time()

    def on_ref(s, m):
        s.ref = (m.pose.position.x, m.pose.position.y)

    def on_err(s, m):
        s.err = math.hypot(m.vector.x, m.vector.y)

    def pm(s, x, y, yaw, stamp):
        m = PoseWithCovarianceStamped()
        m.header.stamp, m.header.frame_id = stamp, 'map'
        m.pose.pose.position.x, m.pose.pose.position.y = float(x), float(y)
        m.pose.pose.orientation.z, m.pose.pose.orientation.w = q(yaw)
        return m

    def step(s):
        dt, now = 0.01, time.time()
        c = s.cmd if now - s.t_cmd < 0.5 else np.zeros(3)
        cy, sy = math.cos(s.x[2]), math.sin(s.x[2])
        want = np.array([cy * c[0] - sy * c[1], sy * c[0] + cy * c[1], c[2]])
        dv = (want - s.v) * dt / TAU
        n = np.hypot(dv[0], dv[1])
        if n > A_LIM * dt:
            dv[:2] *= A_LIM * dt / n
        dv[2] = np.clip(dv[2], -W_LIM * dt, W_LIM * dt)
        s.v += dv
        s.x += s.v * dt
        s.x[2] = wrap(s.x[2])
        t = now - s.t0
        mv = s.sc.get('move')
        if mv:
            name, t_on, at, dur = mv
            s.boxes[name] = np.array(at if s.t_goal0 is not None and t_on <= now - s.t_goal0 < t_on + dur
                                     else s.sc['boxes'][name], float)
        s.hist.append((now, *s.x))
        while len(s.hist) > 1 and s.hist[1][0] <= now - s.delay:
            s.hist.pop(0)
        th, x, y, yaw = s.hist[0]
        st = rclpy.time.Time(seconds=th).to_msg()
        s.pv.publish(s.pm(x, y, yaw, st))
        for name, b in s.boxes.items():
            s.pb[name].publish(s.pm(b[0], b[1], 0.0, s.get_clock().now().to_msg()))
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = st, 'odom', 'base_link'
        o.pose.pose.position.x, o.pose.pose.position.y = float(x), float(y)
        o.pose.pose.orientation.z, o.pose.pose.orientation.w = q(yaw)
        o.twist.twist.linear.x = float(cy * s.v[0] + sy * s.v[1])
        o.twist.twist.linear.y = float(-sy * s.v[0] + cy * s.v[1])
        o.twist.twist.angular.z = float(s.v[2])
        s.po.publish(o)
        for parent, child, px, py, pyaw in (('map', 'odom', 0.0, 0.0, 0.0), ('odom', 'base_link', x, y, yaw)):
            tf = TransformStamped()
            tf.header.stamp, tf.header.frame_id, tf.child_frame_id = st, parent, child
            tf.transform.translation.x, tf.transform.translation.y = float(px), float(py)
            tf.transform.rotation.z, tf.transform.rotation.w = q(pyaw)
            s.tf.sendTransform(tf)
        err = math.hypot(s.ref[0] - s.x[0], s.ref[1] - s.x[1]) if s.ref else s.err
        bx = [tuple(b) for b in s.boxes.values()]
        s.log.append((t, *s.x, s.v[0], s.v[1], err, clearance(s.x[:2], bx), *(s.ref or (math.nan, math.nan))))

    t_goal0 = None


def clearance(p, boxes):
    """Robot centre to the nearest 1 m square (0 inside)."""
    d = 1e3
    for bx, by in boxes:
        dx, dy = max(abs(p[0] - bx) - 0.5, 0.0), max(abs(p[1] - by) - 0.5, 0.0)
        d = min(d, math.hypot(dx, dy))
    return d


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('scenario', choices=SCEN)
    ap.add_argument('--log')
    ap.add_argument('--stack', default='cpp')
    ap.add_argument('--delay', type=float, default=0.08)
    ap.add_argument('--timeout', type=float, default=60.0)
    a = ap.parse_args()
    sc = SCEN[a.scenario]
    rclpy.init()
    s = Sim(sc, a.delay)
    ex = MultiThreadedExecutor(4)
    ex.add_node(s)
    threading.Thread(target=ex.spin, daemon=True).start()
    if not s.ac.wait_for_server(timeout_sec=60):
        print('no navigate_to_pose server')
        return
    time.sleep(4.0)              # costmaps / obstacle cloud up
    results = []
    for gl in sc['goals']:
        gx, gy = gl[0], gl[1]
        gyaw = gl[2] if len(gl) > 2 else s.x[2]
        g = NavigateToPose.Goal()
        g.pose.header.frame_id = 'map'
        g.pose.pose.position.x, g.pose.pose.position.y = float(gx), float(gy)
        g.pose.pose.orientation.z, g.pose.pose.orientation.w = q(gyaw)
        i0 = len(s.log)
        t0 = time.time()
        s.t_goal0 = t0
        gf = s.ac.send_goal_async(g)
        while not gf.done():
            time.sleep(0.01)
        rf = gf.result().get_result_async()
        while not rf.done() and time.time() - t0 < a.timeout:
            time.sleep(0.01)
        status = rf.result().status if rf.done() else 0
        time.sleep(0.3)
        L = np.array(s.log[i0:])
        e = L[:, 6][~np.isnan(L[:, 6])]
        moving = np.hypot(L[:, 4], L[:, 5]) > 0.05
        em = L[moving, 6]
        em = em[~np.isnan(em)]
        r = dict(goal=[gx, gy], status={4: 'ok', 6: 'aborted', 5: 'canceled', 0: 'timeout'}.get(status, status),
                 time=round(time.time() - t0 - 0.3, 2),
                 arrive_mm=round(1e3 * math.hypot(s.x[0] - gx, s.x[1] - gy)),
                 arrive_deg=round(math.degrees(wrap(s.x[2] - gyaw)), 1),
                 v_peak=round(float(np.hypot(L[:, 4], L[:, 5]).max()), 2),
                 track_p95_mm=round(1e3 * float(np.percentile(em, 95))) if len(em) else None,
                 track_max_mm=round(1e3 * float(e.max())) if len(e) else None,
                 min_clear=round(float(L[:, 7].min()), 2) if s.boxes else None)
        results.append(r)
        print(json.dumps(r), flush=True)
    print(json.dumps(dict(summary=a.scenario, stack=a.stack, goals=len(results),
                          ok=sum(r['status'] == 'ok' for r in results),
                          total_time=round(sum(r['time'] for r in results), 2))), flush=True)
    if a.log:
        np.savez(a.log, log=np.array(s.log), boxes=np.array(list(sc['boxes'].values()) or np.zeros((0, 2))),
                 results=json.dumps(results))
    rclpy.shutdown()


if __name__ == '__main__':
    main()
