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
Goals: RViz 2D Goal Pose (/goal_pose) or NavigateToPose. Needs $ROBOT (default rc08).
"""
import os
import tempfile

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
    with open(limits, 'w') as f:
        f.write('controller_server:\n  ros__parameters:\n    FollowPath:\n'
                f'      max_linear_vel: {v}\n      max_linear_acc: {a}\n'
                'planner_server:\n  ros__parameters:\n    Spline:\n'
                f'      max_linear_vel: {v}\n      max_linear_acc: {a}\n')
    return [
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
            launch_arguments={'planner': LC('planner'), 'params_extra': limits}.items()),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('broker', default_value='192.168.4.9', description='Vicon MQTT broker (mqtt.lab)'),
        DeclareLaunchArgument('max_vel', default_value='0.5', description='m/s (nav2.yaml: 2.0)'),
        DeclareLaunchArgument('max_acc', default_value='1.0', description='m/s^2 (nav2.yaml: 3.0)'),
        DeclareLaunchArgument('planner', default_value='Spline'),
        DeclareLaunchArgument('spacing', default_value='0.6', description='coverage lane spacing (m)'),
        OpaqueFunction(function=setup)])
