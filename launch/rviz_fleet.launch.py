import importlib.util
import os
import yaml
from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

WS = os.path.expanduser('~/warehouse_ws')
HUSKIES = {'husky1': '255; 60; 60', 'husky2': '60; 200; 60', 'husky3': '60; 120; 255'}
TF = [('/tf', '/viz/tf'), ('/tf_static', '/viz/tf_static')]


def husky_urdf():
    spec = importlib.util.spec_from_file_location('hm', f'{WS}/launch/husky_model.launch.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.build_urdf()


def topic(value, latched=False):
    return {'Value': value, 'Depth': 5, 'Reliability Policy': 'Reliable',
            'Durability Policy': 'Transient Local' if latched else 'Volatile'}


def display(cls, name, **extra):
    return {'Class': f'rviz_default_plugins/{cls}', 'Name': name,
            'Enabled': True, 'Value': True, **extra}


def model(name, description, prefix):
    return display('RobotModel', name, **{
        'Description Source': 'Topic', 'TF Prefix': prefix,
        'Description Topic': topic(description, True), 'Visual Enabled': True})


def rviz_config():
    shows = [display('Map', 'Map', Topic=topic('/husky1/map', True))]
    for ns, color in HUSKIES.items():
        shows += [
            model(ns, f'/{ns}/robot_description', ns),
            display('LaserScan', f'{ns} scan', Topic=topic(f'/viz/{ns}/scan'),
                    **{'Color Transformer': 'FlatColor', 'Color': color, 'Size (m)': 0.05}),
            display('Path', f'{ns} path', Topic=topic(f'/{ns}/plan'), Color=color,
                    **{'Line Style': 'Billboards', 'Line Width': 0.12})]
    shows += [model('arm1', '/robot_description', 'arm1'),
              model('arm2', '/arm2/robot_description', 'arm2')]
    config = {'Visualization Manager': {
        'Class': '', 'Displays': shows,
        'Global Options': {'Fixed Frame': 'map', 'Frame Rate': 15,
                           'Background Color': '48; 48; 48'},
        'Tools': [{'Class': 'rviz_default_plugins/MoveCamera'}],
        'Views': {'Current': {
            'Class': 'rviz_default_plugins/Orbit', 'Distance': 45.0,
            'Pitch': 1.2, 'Yaw': 3.14,
            'Focal Point': {'X': 4.0, 'Y': -2.0, 'Z': 0.0}}}}}
    with open('/tmp/fleet.rviz', 'w') as f:
        yaml.safe_dump(config, f)
    return '/tmp/fleet.rviz'


def generate_launch_description():
    urdf = husky_urdf()
    actions = [ExecuteProcess(cmd=['python3', f'{WS}/scripts/viz_relay.py', '--ros-args',
                                   '-p', 'use_sim_time:=true'], output='screen')]
    for ns in HUSKIES:
        actions.append(Node(
            package='robot_state_publisher', executable='robot_state_publisher',
            namespace=ns, remappings=TF,
            parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                         'frame_prefix': f'{ns}/', 'use_sim_time': True}]))
    actions.append(Node(package='rviz2', executable='rviz2', arguments=['-d', rviz_config()],
                        remappings=TF, parameters=[{'use_sim_time': True}]))
    return LaunchDescription(actions)
