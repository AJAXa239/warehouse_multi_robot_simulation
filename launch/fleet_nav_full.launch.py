import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import GroupAction, IncludeLaunchDescription, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

FOOTPRINT = '[[0.52, 0.36], [0.52, -0.36], [-0.52, -0.36], [-0.52, 0.36]]'
NAV = get_package_share_directory('nav2_bringup')


def fix_topics(node, ns):
    if isinstance(node, dict):
        for key, val in node.items():
            if key in ('topic', 'scan_topic') and val in ('scan', '/scan'):
                node[key] = f'/{ns}/scan'
            elif key == 'odom_topic' and val in ('odom', '/odom'):
                node[key] = f'/{ns}/odom'
            else:
                fix_topics(val, ns)


def make_params(ns, x, y):
    with open(os.path.join(NAV, 'params', 'nav2_params.yaml')) as f:
        p = yaml.safe_load(f.read().replace('base_footprint', 'base_link'))
    fix_topics(p, ns)

    amcl = p['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': 0.0}

    for name in ('local_costmap', 'global_costmap'):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c['footprint'] = FOOTPRINT
        c['inflation_layer']['inflation_radius'] = 0.75

    ctrl = p['controller_server']['ros__parameters']
    ctrl['controller_frequency'] = 10.0
    ctrl['FollowPath'].update({'batch_size': 1000, 'model_dt': 0.1, 'time_steps': 30})

    path = f'/tmp/nav2_{ns}.yaml'
    with open(path, 'w') as f:
        yaml.safe_dump(p, f)
    return path


def include(file, args):
    return GroupAction([IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(NAV, 'launch', file)),
        launch_arguments=args.items())])


def generate_launch_description():
    with open(os.path.expanduser('~/warehouse_ws/spawns.yaml')) as f:
        spawns = yaml.safe_load(f)

    actions = []

    for i, (ns, pos) in enumerate(spawns.items()):
        robot = [
            Node(package='ros_gz_bridge', executable='parameter_bridge',
                 name=f'bridge_{ns}', arguments=[
                     f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                     f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                     f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                     f'/{ns}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
                 ]),
            Node(package='tf2_ros', executable='static_transform_publisher',
                 namespace=ns,
                 remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
                 arguments=['--x', '0.474', '--z', '0.127',
                            '--frame-id', 'base_link', '--child-frame-id', 'laser'],
                 parameters=[{'use_sim_time': True}]),
            include('bringup_launch.py', {
                'namespace': ns,
                'use_namespace': 'True',
                'slam': 'False',
                'map': os.path.join(NAV, 'maps', 'warehouse.yaml'),
                'params_file': make_params(ns, pos['x'], pos['y']),
                'use_sim_time': 'True',
                'autostart': 'True',
            }),
        ]
        actions.append(TimerAction(period=5.0 + 25.0 * i, actions=robot))

    if os.environ.get('RVIZ') == '1':
        actions.append(include('rviz_launch.py', {
        'namespace': 'husky1',
        'use_namespace': 'True',
        'use_sim_time': 'True',
        'rviz_config': os.path.join(NAV, 'rviz', 'nav2_namespaced_view.rviz'),
    }))
    return LaunchDescription(actions)
