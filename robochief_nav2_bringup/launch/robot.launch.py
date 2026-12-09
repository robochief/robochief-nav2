"""One robot of an FMS fleet, namespaced /<name>: Nav2 (planner, controller, behaviours, BT) with
nav2.yaml + fleet.yaml, TF on /<name>/tf; sim:=true adds fake_base.py at (x, y, yaw).
The FMS drives it through FollowPath (robochief-fms nav2_relay.py); NavigateToPose plans on /map.

    ros2 launch robochief_nav2_bringup robot.launch.py name:=sim01 sim:=true x:=0 y:=-3.5 max_vel:=0.8
"""
import os
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def nodes(context):
    share = get_package_share_directory('robochief_nav2_bringup')
    name = LC('name').perform(context)
    v = LC('max_vel').perform(context)
    with open(os.path.join(share, 'config', 'navigate.xml')) as f:
        xml = f.read().replace('PLANNER', LC('planner').perform(context))
    bt = os.path.join(tempfile.gettempdir(), f'robochief_navigate_{name}.xml')
    with open(bt, 'w') as f:
        f.write(xml)
    params = [RewrittenYaml(source_file=os.path.join(share, 'config', f), root_key=name, convert_types=True,
                            param_rewrites={'max_linear_vel': v})
              for f in ('nav2.yaml', 'fleet.yaml')]
    tf = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    kw = dict(namespace=name, remappings=tf, output='screen')
    names = ['planner_server', 'controller_server', 'behavior_server', 'bt_navigator']
    out = [Node(package='nav2_planner', executable='planner_server', parameters=params, **kw),
           Node(package='nav2_controller', executable='controller_server', parameters=params, **kw),
           Node(package='nav2_behaviors', executable='behavior_server', parameters=params, **kw),
           Node(package='nav2_bt_navigator', executable='bt_navigator', **kw,
                parameters=params + [{'default_nav_to_pose_bt_xml': bt, 'default_nav_through_poses_bt_xml': bt}]),
           Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                namespace=name, output='screen', parameters=[{'autostart': True, 'node_names': names}])]
    if LC('sim').perform(context) == 'true':
        out.append(Node(package='robochief_nav2_bringup', executable='fake_base.py', **kw,
                        parameters=[{k: float(LC(k).perform(context)) for k in ('x', 'y', 'yaw')}]))
    return out


def generate_launch_description():
    return LaunchDescription([DeclareLaunchArgument(k, default_value=d) for k, d in (
        ('name', 'sim01'), ('sim', 'false'), ('x', '0.0'), ('y', '0.0'), ('yaw', '0.0'),
        ('max_vel', '2.0'), ('planner', 'Spline'))] + [OpaqueFunction(function=nodes)])
