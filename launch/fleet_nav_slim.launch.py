import os
import numpy as np
import yaml
from PIL import Image
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import TimerAction
from launch_ros.actions import ComposableNodeContainer
from launch_ros.descriptions import ComposableNode

NAV = get_package_share_directory('nav2_bringup')
FOOTPRINT = '[[0.52, 0.36], [0.52, -0.36], [-0.52, -0.36], [-0.52, 0.36]]'
TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
CMD = [('cmd_vel', 'cmd_vel_nav')]
SHRINK = 3


def coarse_map():
    src = os.path.join(NAV, 'maps')
    with open(os.path.join(src, 'warehouse.yaml')) as f:
        info = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(src, info['image'])).convert('L'))[::-1]
    h, w = (s // SHRINK * SHRINK for s in img.shape)
    # the darkest pixel wins, so thin walls survive
    small = img[:h, :w].reshape(h // SHRINK, SHRINK, w // SHRINK, SHRINK).min(axis=(1, 3))
    Image.fromarray(small[::-1].copy()).save('/tmp/warehouse_coarse.pgm')
    info['image'] = '/tmp/warehouse_coarse.pgm'
    info['resolution'] *= SHRINK
    with open('/tmp/warehouse_coarse.yaml', 'w') as f:
        yaml.safe_dump(info, f)
    return '/tmp/warehouse_coarse.yaml'


def walk(node, ns):
    if not isinstance(node, dict):
        return
    for key, val in node.items():
        if key in ('topic', 'scan_topic') and val in ('scan', '/scan'):
            node[key] = f'/{ns}/scan'
        elif key == 'odom_topic' and val in ('odom', '/odom'):
            node[key] = f'/{ns}/odom'
        elif key == 'ros__parameters':
            val['use_sim_time'] = True
            walk(val, ns)
        else:
            walk(val, ns)


def make_params(ns, x, y, map_yaml):
    with open(os.path.join(NAV, 'params', 'nav2_params.yaml')) as f:
        p = yaml.safe_load(f.read().replace('base_footprint', 'base_link'))
    walk(p, ns)
    p['map_server'] = {'ros__parameters': {'use_sim_time': True, 'yaml_filename': map_yaml}}

    amcl = p['amcl']['ros__parameters']
    amcl.update({'set_initial_pose': True, 'min_particles': 300, 'max_particles': 800,
                 'initial_pose': {'x': x, 'y': y, 'z': 0.0, 'yaw': 0.0}})

    for name in ('local_costmap', 'global_costmap'):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c['footprint'] = FOOTPRINT
        c['resolution'] = 0.1
        c['inflation_layer']['inflation_radius'] = 0.75

    ctrl = p['controller_server']['ros__parameters']
    ctrl['controller_frequency'] = 10.0
    ctrl['FollowPath'].update({'batch_size': 1000, 'model_dt': 0.1, 'time_steps': 30})

    path = f'/tmp/nav2_{ns}.yaml'
    with open(path, 'w') as f:
        yaml.safe_dump({ns: p}, f)
    return path


def stack(ns, params):
    def node(package, plugin, name, extra=()):
        return ComposableNode(package=package, plugin=plugin, name=name, namespace=ns,
                              parameters=[params], remappings=TF + list(extra))

    def manager(name, nodes):
        return ComposableNode(
            package='nav2_lifecycle_manager', plugin='nav2_lifecycle_manager::LifecycleManager',
            name=name, namespace=ns,
            parameters=[{'use_sim_time': True, 'autostart': True,
                         'bond_timeout': 0.0, 'node_names': nodes}])

    return ComposableNodeContainer(
        name='nav2_container', namespace=ns, package='rclcpp_components',
        executable='component_container_isolated', parameters=[params],
        remappings=TF, output='screen',
        composable_node_descriptions=[
            node('nav2_map_server', 'nav2_map_server::MapServer', 'map_server'),
            node('nav2_amcl', 'nav2_amcl::AmclNode', 'amcl'),
            manager('lifecycle_manager_localization', ['map_server', 'amcl']),
            node('nav2_controller', 'nav2_controller::ControllerServer',
                 'controller_server', CMD),
            node('nav2_planner', 'nav2_planner::PlannerServer', 'planner_server'),
            node('nav2_behaviors', 'behavior_server::BehaviorServer', 'behavior_server', CMD),
            node('nav2_bt_navigator', 'nav2_bt_navigator::BtNavigator', 'bt_navigator'),
            node('nav2_velocity_smoother', 'nav2_velocity_smoother::VelocitySmoother',
                 'velocity_smoother', CMD),
            node('nav2_collision_monitor', 'nav2_collision_monitor::CollisionMonitor',
                 'collision_monitor'),
            manager('lifecycle_manager_navigation',
                    ['controller_server', 'planner_server', 'behavior_server',
                     'bt_navigator', 'velocity_smoother', 'collision_monitor']),
        ])


def generate_launch_description():
    with open(os.path.expanduser('~/warehouse_ws/spawns.yaml')) as f:
        spawns = yaml.safe_load(f)
    map_yaml = coarse_map()
    actions = []
    for i, (ns, pos) in enumerate(spawns.items()):
        params = make_params(ns, pos['x'], pos['y'], map_yaml)
        actions.append(TimerAction(period=5.0 + 25.0 * i, actions=[
            *bridges(ns), stack(ns, params)]))
    return LaunchDescription(actions)


def bridges(ns):
    from launch_ros.actions import Node
    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', name=f'bridge_{ns}',
             arguments=[f'/{ns}/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
                        f'/{ns}/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
                        f'/{ns}/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
                        f'/{ns}/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V']),
        Node(package='tf2_ros', executable='static_transform_publisher', namespace=ns,
             remappings=TF, parameters=[{'use_sim_time': True}],
             arguments=['--x', '0.474', '--z', '0.127',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser']),
    ]
