# Copyright 2026 TU Dortmund University
# SPDX-License-Identifier: Apache-2.0
"""Shared /map for a fleet: map:=<grid map.yaml> is converted (grid_map.py) and served.

    ros2 launch robochief_nav2_bringup map.launch.py map:=<grid map.yaml>
"""
import os
import subprocess
import tempfile

from ament_index_python.packages import get_package_prefix
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def nodes(context):
    src = os.path.expanduser(LaunchConfiguration('map').perform(context))
    stem = os.path.join(tempfile.gettempdir(), 'grid_map_' + os.path.splitext(os.path.basename(src))[0])
    tool = os.path.join(get_package_prefix('robochief_nav2_bringup'), 'lib', 'robochief_nav2_bringup', 'grid_map.py')
    subprocess.run(['python3', tool, src, stem], check=True)
    return [Node(package='nav2_map_server', executable='map_server', output='screen',
                 parameters=[{'yaml_filename': stem + '.yaml'}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_map',
                 output='screen', parameters=[{'autostart': True, 'node_names': ['map_server']}])]


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument('map'), OpaqueFunction(function=nodes)])
