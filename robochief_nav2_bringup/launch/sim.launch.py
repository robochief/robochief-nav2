"""One sim robot to try by hand: FMS map as /map, Nav2 in /<name> with fake_base.py, and RViz
whose "2D Goal Pose" sends NavigateToPose goals (SplinePlanner -> TrajectoryController).

    ros2 launch robochief_nav2_bringup sim.launch.py map:=~/Works/robochief-fms/maps/racetrack_4.yaml
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('robochief_nav2_bringup')
    launch = lambda f, **a: IncludeLaunchDescription(  # noqa: E731
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', f)), launch_arguments=a.items())
    return LaunchDescription([
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/Works/robochief-fms/maps/racetrack_4.yaml')),
        DeclareLaunchArgument('x', default_value='-7.5'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('max_vel', default_value='3.0'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        launch('map.launch.py', map=LC('map')),
        launch('robot.launch.py', name='sim01', sim='true', x=LC('x'), y=LC('y'), max_vel=LC('max_vel'),
               planner=LC('planner')),
        Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'sim.rviz')],
             remappings=[('/tf', '/sim01/tf'), ('/tf_static', '/sim01/tf_static')], output='log'),
    ])
