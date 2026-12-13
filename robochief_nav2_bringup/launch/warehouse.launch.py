"""RoboChief (URDF, gazebo_ros2_control omni drive, 2D lidar) in the Gazebo small warehouse with
walking humans (humans:=true, default off), driven by this Nav2 stack (SplinePlanner + TrajectoryController with swerve), RViz.

    source ~/Works/sim_ws/install/setup.bash && source ~/Works/robochief_ws/install/setup.bash
    source ~/Works/robochief_nav2_ws/install/setup.bash
    ros2 launch robochief_nav2_bringup warehouse.launch.py [humans:=true|false] [localization:=truth|amcl|odom] [gui:=false]
                                                     [show_bt:=true] [rear_camera:=d455|d435|d405|none] [dock:="x y yaw"|none]

Goals, waypoints, docking: RViz "Nav2 Goal" and the Navigation panel (or ros2 run robochief_nav2_bringup dock.py)
dock: a panel with an AprilTag at x y, facing yaw (models/dock). The robot's rear RealSense sees the tag,
apriltag_ros gives TF camera -> dock_tag, config/docking.xml backs the robot up to it.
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
    sdf = humans.world(sdf, people)
    camera, dock, docking = LC('rear_camera').perform(context), LC('dock').perform(context), []
    if dock != 'none':
        dx, dy, dyaw = dock.split()
        models = os.path.join(share, 'models', 'dock')      # z 0.033: the warehouse's floor
        with open(os.path.join(models, 'dock.sdf')) as f:
            model = f.read().replace('DIR', models).replace('POSE', f'{dx} {dy} 0.033 0 0 {dyaw}')
        i = sdf.rindex('</world>')
        sdf = sdf[:i] + model + sdf[i:]
        docking.append(Node(package='tf2_ros', executable='static_transform_publisher', name='dock_pose',
                            arguments=['--x', dx, '--y', dy, '--yaw', dyaw, '--frame-id', 'map', '--child-frame-id', 'dock']))
    if camera != 'none':
        docking.append(Node(package='apriltag_ros', executable='apriltag_node', name='apriltag', output='screen',
                            remappings=[('image_rect', '/camera/color/image_raw'), ('camera_info', '/camera/color/camera_info')],
                            parameters=[os.path.join(share, 'config', 'apriltag.yaml'), {'use_sim_time': True}]))
    world = os.path.join(tempfile.gettempdir(), 'robochief_warehouse.world')
    with open(world, 'w') as f:
        f.write(sdf)
    x, y, yaw = (float(LC(k).perform(context)) for k in ('x', 'y', 'yaw'))
    sim = {'use_sim_time': True}
    sim_robot = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(gz, 'launch', 'robochief_warehouse.launch.py')),
        launch_arguments={'x': str(x), 'y': str(y), 'yaw': str(yaw), 'world': world, 'rear_camera': camera,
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
        launch_arguments={'use_sim_time': 'true', 'planner': LC('planner'), 'show_bt': LC('show_bt'),
                          'params_extra': os.path.join(share, 'config', 'warehouse.yaml')}.items())
    rviz = Node(package='rviz2', executable='rviz2', arguments=['-d', os.path.join(share, 'config', 'warehouse.rviz')],
                parameters=[sim], output='log')
    # gzserver needs a few seconds for the warehouse and the controllers before TF exists.
    walk = [Node(package='robochief_nav2_bringup', executable='humans.py', output='screen')] \
        if people else []
    return [sim_robot, rviz] + walk + docking + [TimerAction(period=8.0, actions=loc + [nav])]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('humans', default_value='false', description='walking people'),
        DeclareLaunchArgument('localization', default_value='truth', description='truth | amcl | odom'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('rear_camera', default_value='d455', description='d455 | d435 | d405 | none'),
        DeclareLaunchArgument('dock', default_value='-6.55 1.2 0.0', description='dock pose "x y yaw" (map), or none'),
        DeclareLaunchArgument('show_bt', default_value='false', description='behaviour tree in the browser, port 8099'),
        DeclareLaunchArgument('gui', default_value='true', description='Gazebo client window'),
        OpaqueFunction(function=setup)])
