# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""One sim robot to try by hand, no Gazebo: grid map (maps/racetrack_grid.yaml) as /map, Nav2 in /<name> with fake_base.py, and RViz
whose "2D Goal Pose" sends NavigateToPose goals (SplinePlanner -> TrajectoryController).
Coverage: "Publish Point" clicks build a polygon, "2D Pose Estimate" sets the start pose and heading
and starts the coverage_server (boustrophedon lanes along that heading).

    ros2 launch robochief_nav2_bringup sim.launch.py [map:=<grid map.yaml>]
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    share = get_package_share_directory('robochief_nav2_bringup')
    launch = lambda f, **a: IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)), launch_arguments=a.items())
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.join(share, 'maps', 'racetrack_grid.yaml')),
        DeclareLaunchArgument('x', default_value='-7.5'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('max_vel', default_value='3.0'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('spacing', default_value='0.6'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('vicon', default_value='false'),
        DeclareLaunchArgument('max_offset', default_value='1.0'),
        launch('map.launch.py', map=LC('map')),
        launch('robot.launch.py', name='sim01', sim='true', x=LC('x'), y=LC('y'), yaw=LC('yaw'), max_vel=LC('max_vel'), vicon=LC('vicon'), max_offset=LC('max_offset'),
               planner=LC('planner')),
        Node(package='robochief_nav2_plugins', executable='coverage_server', namespace='sim01', output='screen',
             parameters=[{'spacing': ParameterValue(LC('spacing'), value_type=float)}]),
        Node(package='rviz2', condition=IfCondition(LC('rviz')), executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'sim.rviz')],
             remappings=[('/tf', '/sim01/tf'), ('/tf_static', '/sim01/tf_static')], output='log'),
    ])
