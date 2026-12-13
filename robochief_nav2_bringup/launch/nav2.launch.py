# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Nav2 with the RoboChief plugins. planner:=Spline|Smac|ThetaStar. Needs TF map->base_link and
an obstacle source: by default a PointCloud2 on /vicon_obstacles (ViconLayer), with
params_extra:=config/warehouse.yaml a static /map and a 2D lidar on /scan.
params_extra:= a yaml over nav2.yaml (e.g. warehouse.yaml)."""
import glob
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    share = get_package_share_directory('robochief_nav2_bringup')
    params = os.path.join(share, 'config', 'nav2.yaml')
    sim = LaunchConfiguration('use_sim_time').perform(context) == 'true'
    planned = ['navigate.xml', 'navigate_through_poses.xml']       # trees with the planner's name to fill in
    bts = [os.path.join(tempfile.gettempdir(), 'robochief_' + n) for n in planned]
    for name, bt in zip(planned, bts):
        with open(os.path.join(share, 'config', name)) as f:
            xml = f.read().replace('PLANNER', LaunchConfiguration('planner').perform(context))
        with open(bt, 'w') as f:
            f.write(xml)
    extra = LaunchConfiguration('params_extra').perform(context)
    common = [params] + ([extra] if extra else []) + [{'use_sim_time': sim}]
    names = ['planner_server', 'controller_server', 'behavior_server', 'bt_navigator', 'waypoint_follower']
    out = [Node(package='nav2_planner', executable='planner_server', parameters=common, output='screen'),
           Node(package='nav2_controller', executable='controller_server', parameters=common, output='screen'),
           Node(package='nav2_behaviors', executable='behavior_server', parameters=common, output='screen'),
           Node(package='nav2_bt_navigator', executable='bt_navigator', output='screen',
                parameters=common + [{'default_nav_to_pose_bt_xml': bts[0], 'default_nav_through_poses_bt_xml': bts[1]}]),
           Node(package='nav2_waypoint_follower', executable='waypoint_follower', parameters=common, output='screen'),
           Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                parameters=[{'autostart': True, 'node_names': names, 'use_sim_time': sim}], output='screen')]
    if LaunchConfiguration('show_bt').perform(context) == 'true':
        trees = [f for f in sorted(glob.glob(os.path.join(share, 'config', '*.xml'))) if os.path.basename(f) not in planned]
        out.append(Node(package='robochief_nav2_bringup', executable='bt_viewer.py', output='screen', arguments=bts + trees))
    return out


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('params_extra', default_value=''),
        DeclareLaunchArgument('show_bt', default_value='false', description='behaviour tree in the browser, port 8099'),
        OpaqueFunction(function=nodes)])
