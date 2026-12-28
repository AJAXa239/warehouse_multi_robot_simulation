import os
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

FOOTPRINT = '[[0.52, 0.36], [0.52, -0.36], [-0.52, -0.36], [-0.52, 0.36]]'


def setup(context):
    x = float(LaunchConfiguration('x').perform(context))
    y = float(LaunchConfiguration('y').perform(context))
    nav = get_package_share_directory('nav2_bringup')

    with open(os.path.join(nav, 'params', 'nav2_params.yaml')) as f:
        text = f.read().replace('base_footprint', 'base_link')
    p = yaml.safe_load(text)

    amcl = p['amcl']['ros__parameters']
    amcl['set_initial_pose'] = True
    amcl['initial_pose'] = {'x': x, 'y': y, 'z': 0.0, 'yaw': 0.0}

    for name in ('local_costmap', 'global_costmap'):
        c = p[name][name]['ros__parameters']
        c.pop('robot_radius', None)
        c['footprint'] = FOOTPRINT
        c['inflation_layer']['inflation_radius'] = 0.75

    p['controller_server']['ros__parameters']['general_goal_checker'].update(
        {'xy_goal_tolerance': 0.1, 'yaw_goal_tolerance': 0.1})

    follow = p['controller_server']['ros__parameters']['FollowPath']
    if 'batch_size' in follow:
        follow['batch_size'] = 1000   # lighter on the CPU

    params = '/tmp/husky_nav2.yaml'
    with open(params, 'w') as f:
        yaml.safe_dump(p, f)

    def include(file, args):
        return IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(nav, 'launch', file)),
            launch_arguments=args.items())

    return [
        Node(package='ros_gz_bridge', executable='parameter_bridge', arguments=[
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            '/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            
        ]),
        Node(package='tf2_ros', executable='static_transform_publisher',
             arguments=['--x', '0.474', '--z', '0.127',
                        '--frame-id', 'base_link', '--child-frame-id', 'laser'],
             parameters=[{'use_sim_time': True}]),
        include('bringup_launch.py', {
            'map': os.path.join(nav, 'maps', 'warehouse.yaml'),
            'params_file': params,
            'use_sim_time': 'True',
            'autostart': 'True',
        }),
        include('rviz_launch.py', {'use_sim_time': 'True'}),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('x'),
        DeclareLaunchArgument('y'),
        OpaqueFunction(function=setup),
    ])
