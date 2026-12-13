"""This Nav2 stack on a real robot in the Vicon lab (rc08), on top of robochief_ros2_control's bringup.

    # control stack (robochief-ros2-control rc08-nav): drive, EKF, Vicon map->odom, no wp_follower
    ros2 launch robochief_ros2_control bringup.launch.py use_crazyflie_imu:=true vesc_transport:=serial \\
        use_vicon:=true vicon_pose_topic:=/$ROBOT/vicon_pose use_wp_follower:=false use_rviz:=false
    ros2 launch robochief_nav2_bringup lab.launch.py max_vel:=0.5 max_acc:=1.0      # <- this file
    (scripts/lab.sh start|stop|status runs both on the robot)

This launch:
- Vicon MQTT subscriber, every tracked object -> /<name>/vicon_pose (robochief_navigation config/vicon_nav/vicon_mqtt.yaml).
- vicon_obstacles.py: every Vicon object except $ROBOT -> /vicon_obstacles (polygons: obstacles.yaml there,
  default a 1 m square), which the ViconLayer puts in both costmaps.
- nav2.launch.py (SplinePlanner + TrajectoryController with swerve), limits from max_vel / max_acc.
- coverage_server: RViz Publish Point corners + 2D Pose Estimate start -> boustrophedon coverage.
FMS (robochief-fms nav2 mode): fleet:=true max_offset:=0.25 map:=<the FMS map.yaml>, nav2_relay.py <robot> <broker> /follow_path.
Goals: RViz "Nav2 Goal" + Navigation panel, /goal_pose or NavigateToPose. Needs $ROBOT (default rc08).
"""
import os
import tempfile

import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def setup(context):
    robot = os.environ.get('ROBOT') or 'rc08'
    share = get_package_share_directory('robochief_nav2_bringup')
    cfg = os.path.join(get_package_share_directory('robochief_navigation'), 'config', 'vicon_nav')
    vicon_cfg = os.path.join(cfg, 'vicon_mqtt.yaml')
    v, a = (float(LC(k).perform(context)) for k in ('max_vel', 'max_acc'))
    limits = os.path.join(tempfile.gettempdir(), 'robochief_lab_limits.yaml')
    ctrl = {'max_linear_vel': v, 'max_linear_acc': a, 'swerve_max_offset': float(LC('max_offset').perform(context))}
    over = {'controller_server': {'ros__parameters': {'FollowPath': ctrl}},
            'planner_server': {'ros__parameters': {'Spline': {'max_linear_vel': v, 'max_linear_acc': a}}}}
    if LC('fleet').perform(context) == 'true':      # as fleet.yaml: fixed heading 0/180, goal yaw not checked
        ctrl['fixed_headings'] = [0.0, 3.14159265]
        over['controller_server']['ros__parameters']['goal_checker'] = {'yaw_goal_tolerance': 3.15}
    fms_map = os.path.expanduser(LC('map').perform(context))
    extra = []
    if fms_map:      # FMS map walls in both costmaps (served here as /map), inflated like the Vicon objects
        static = {'plugin': 'nav2_costmap_2d::StaticLayer', 'map_topic': '/map', 'map_subscribe_transient_local': True}
        for cm in ('global_costmap', 'local_costmap'):
            over[cm] = {cm: {'ros__parameters': {'plugins': ['static_layer', 'vicon_layer', 'inflation_layer'],
                                                 'static_layer': dict(static)}}}  # no YAML alias: rcl rejects it
        extra = [IncludeLaunchDescription(PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'map.launch.py')),
                                          launch_arguments={'map': fms_map}.items())]
    with open(limits, 'w') as f:
        yaml.safe_dump(over, f)
    return extra + [
        Node(package='vicon_subscriber', executable='sub_mqtt', name='RosPublisher', output='screen',
             parameters=[vicon_cfg, {'path_to_config': vicon_cfg, 'mqtt_ip': LC('broker'),
                                     'mqtt_client_name': f'ROS2-sub-{robot}-nav2-'}]),
        Node(package='robochief_navigation', executable='vicon_obstacles.py', name='vicon_obstacles', output='screen',
             parameters=[{'robot_name': robot, 'config': os.path.join(cfg, 'obstacles.yaml'), 'rate': 20.0}]),
        # coverage: RViz "Publish Point" corners -> /clicked_point, "2D Pose Estimate" start -> /coverage_start.
        # Obstacles from the global costmap (the Vicon objects): cells >= 99 = the objects grown by the robot radius.
        Node(package='robochief_nav2_plugins', executable='coverage_server', output='screen',
             parameters=[{'map_topic': '/global_costmap/costmap', 'lethal_threshold': 99,
                          'spacing': float(LC('spacing').perform(context))}]),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'nav2.launch.py')),
            launch_arguments={'planner': LC('planner'), 'params_extra': limits, 'show_bt': LC('show_bt')}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('broker', default_value='192.168.4.9', description='Vicon MQTT broker (mqtt.lab)'),
        DeclareLaunchArgument('max_vel', default_value='0.5', description='m/s (nav2.yaml: 2.0)'),
        DeclareLaunchArgument('max_acc', default_value='1.0', description='m/s^2 (nav2.yaml: 3.0)'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('fleet', default_value='false',
                              description='FMS robot (nav2_relay.py FollowPath): fixed heading 0/180 like fleet.yaml'),
        DeclareLaunchArgument('max_offset', default_value='1.0', description='swerve m (FMS: half a grid cell)'),
        DeclareLaunchArgument('map', default_value='',
                              description='FMS map.yaml: its walls go in the costmaps (static layer, /map served here)'),
        DeclareLaunchArgument('spacing', default_value='0.6', description='coverage lane spacing (m)'),
        DeclareLaunchArgument('show_bt', default_value='false', description='behaviour tree in the browser, port 8099'),
        OpaqueFunction(function=setup)])
