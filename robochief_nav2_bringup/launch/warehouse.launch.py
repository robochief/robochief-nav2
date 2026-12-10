"""RoboChief (URDF, gazebo_ros2_control omni drive, 2D lidar) in the Gazebo small warehouse with
walking humans, driven by this Nav2 stack (SplinePlanner + TrajectoryController with swerve), RViz.

    source ~/Works/sim_ws/install/setup.bash && source ~/Works/robochief_ws/install/setup.bash
    source ~/Works/robochief_nav2_ws/install/setup.bash
    ros2 launch robochief_nav2_bringup warehouse.launch.py [humans:=true] [localization:=truth|amcl|odom] [gui:=false]

Goals: RViz "2D Goal Pose".
localization: truth = map->odom from Gazebo ground truth (scripts/gazebo_truth.py), the stand-in for
Vicon on the lab robots (default: the omni wheels slip in Gazebo and the odometry drifts by metres,
more than AMCL recovers from); amcl = AMCL on /scan from the spawn pose; odom = static map->odom.
Humans: scripts/humans.py (routes in HUMANS, ~1 m/s), written into a copy of the no-roof warehouse
world: animated actors + invisible collision cylinders that the lidar (and the costmaps) see.
Needs robochief_gazebo (robochief_ws) and small_warehouse_world (sim_ws).
"""
import os
import sys
import tempfile

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node

def setup(context):
    share = get_package_share_directory('robochief_nav2_bringup')
    gz = get_package_share_directory('robochief_gazebo')
    wh = get_package_share_directory('small_warehouse_world')
    world = os.path.join(wh, 'worlds', 'no_roof_small_warehouse', 'no_roof_small_warehouse.world')
    people = LC('humans').perform(context) == 'true'
    with open(world) as f:
        sdf = f.read()
    sys.path.insert(0, os.path.join(get_package_prefix('robochief_nav2_bringup'), 'lib', 'robochief_nav2_bringup'))
    import humans
    world = os.path.join(tempfile.gettempdir(), 'robochief_warehouse.world')
    with open(world, 'w') as f:
        f.write(humans.world(sdf, people))
    x, y, yaw = (float(LC(k).perform(context)) for k in ('x', 'y', 'yaw'))
    sim = {'use_sim_time': True}
    sim_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'robochief_warehouse.launch.py')),
        launch_arguments={'x': str(x), 'y': str(y), 'yaw': str(yaw), 'world': world,
                          'headless': 'False' if LC('gui').perform(context) == 'true' else 'True'}.items())
    loc = [Node(package='nav2_map_server', executable='map_server', name='map_server', output='screen',
                parameters=[{'yaml_filename': os.path.join(gz, 'maps', 'warehouse.yaml')}, sim])]
    managed = ['map_server']
    mode = LC('localization').perform(context)
    if mode == 'truth':
        loc.append(Node(package='robochief_nav2_bringup', executable='gazebo_truth.py', output='screen'))
    elif mode == 'amcl':
        loc.append(Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
                        parameters=[os.path.join(gz, 'config', 'nav2_params_sim.yaml'), sim,
                                    {'initial_pose.x': x, 'initial_pose.y': y, 'initial_pose.yaw': yaw,
                                     'set_initial_pose': True}]))
        managed.append('amcl')
    else:   # wheel odometry starts at zero where the robot spawns: map->odom = spawn pose
        loc.append(Node(package='tf2_ros', executable='static_transform_publisher', parameters=[sim],
                        arguments=['--x', str(x), '--y', str(y), '--yaw', str(yaw),
                                   '--frame-id', 'map', '--child-frame-id', 'odom']))
    loc.append(Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                    name='lifecycle_manager_localization', output='screen',
                    parameters=[{'autostart': True, 'node_names': managed}, sim]))
    nav = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'nav2.launch.py')),
        launch_arguments={'use_sim_time': 'true', 'planner': LC('planner'),
                          'params_extra': os.path.join(share, 'config', 'warehouse.yaml')}.items())
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'warehouse.rviz')],
                parameters=[sim], output='log')
    # gzserver needs a few seconds for the warehouse and the controllers before TF exists.
    walk = [Node(package='robochief_nav2_bringup', executable='humans.py', output='screen')] \
        if people else []
    return [sim_robot, rviz] + walk + [TimerAction(period=8.0, actions=loc + [nav])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('humans', default_value='true'),
        DeclareLaunchArgument('localization', default_value='truth', description='truth | amcl | odom'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo client window'),
        OpaqueFunction(function=setup)])
