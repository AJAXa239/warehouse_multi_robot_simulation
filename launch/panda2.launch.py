import importlib.util
import os
import xml.etree.ElementTree as ET
import yaml
from launch import LaunchDescription
from launch.actions import RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from moveit_configs_utils import MoveItConfigsBuilder

NS = 'arm2'
BASE = (12.29, -17.15)
CONTROLLERS = '/tmp/panda2_controllers.yaml'
TF = [('/tf', 'tf'), ('/tf_static', 'tf_static')]


def load(name):
    path = os.path.expanduser(f'~/warehouse_ws/launch/{name}.launch.py')
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def generate_launch_description():
    gz, mv = load('panda_gz'), load('panda_moveit')
    gz.BASE_X, gz.BASE_Y = BASE

    robot = ET.fromstring(gz.build_urdf())
    for plugin in robot.iter('plugin'):
        if plugin.get('filename') == 'gz_ros2_control-system':
            plugin.find('parameters').text = CONTROLLERS
            ros = ET.SubElement(plugin, 'ros')
            ET.SubElement(ros, 'namespace').text = f'/{NS}'
            ET.SubElement(ros, 'remapping').text = '/tf:=tf'
        for tag in ('attach_topic', 'detach_topic'):
            topic = plugin.find(tag)
            if topic is not None:
                topic.text = topic.text.replace('/suction/', '/suction2/')
    urdf = ET.tostring(robot, encoding='unicode')

    arm = {'joints': gz.ARM, 'command_interfaces': ['position'],
           'state_interfaces': ['position', 'velocity']}
    with open(CONTROLLERS, 'w') as f:
        yaml.safe_dump({
            f'/{NS}/controller_manager': {'ros__parameters': {
                'update_rate': 100,
                'joint_state_broadcaster': {
                    'type': 'joint_state_broadcaster/JointStateBroadcaster'},
                'panda_arm_controller': {
                    'type': 'joint_trajectory_controller/JointTrajectoryController'}}},
            f'/{NS}/panda_arm_controller': {'ros__parameters': arm},
        }, f)

    params = (MoveItConfigsBuilder('moveit_resources_panda')
              .robot_description(file_path='config/panda.urdf.xacro')
              .robot_description_semantic(file_path='config/panda.srdf')
              .planning_pipelines(pipelines=['ompl'])
              .to_moveit_configs()).to_dict()
    params.update({
        'robot_description': urdf,
        'robot_description_semantic': mv.build_srdf(),
        'moveit_controller_manager':
            'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['panda_arm_controller'],
            'panda_arm_controller': {
                'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                'default': True, 'joints': gz.ARM}},
        'use_sim_time': True,
    })

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', urdf, '-name', 'panda2'])
    spawner = Node(package='controller_manager', executable='spawner',
                   arguments=['joint_state_broadcaster', 'panda_arm_controller',
                              '-c', f'/{NS}/controller_manager',
                              '--controller-manager-timeout', '120'])
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=NS, remappings=TF,
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawner])),
        Node(package='moveit_ros_move_group', executable='move_group', namespace=NS,
             remappings=TF, output='screen', parameters=[params]),
    ])
