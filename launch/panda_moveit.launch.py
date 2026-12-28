import importlib.util
import os
import xml.etree.ElementTree as ET
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node
from moveit_configs_utils import MoveItConfigsBuilder


def load_urdf():
    path = os.path.expanduser('~/warehouse_ws/launch/panda_gz.launch.py')
    spec = importlib.util.spec_from_file_location('panda_gz', path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.build_urdf(), module.ARM, module.HAND


def build_srdf():
    share = get_package_share_directory('moveit_resources_panda_moveit_config')
    srdf = ET.parse(os.path.join(share, 'config', 'panda.srdf')).getroot()
    for vj in srdf.findall('virtual_joint'):
        srdf.remove(vj)
    for other in ('panda_link0', 'panda_link1'):
        ET.SubElement(srdf, 'disable_collisions',
                      link1='pedestal', link2=other, reason='Adjacent')
    for other in ('panda_hand', 'panda_leftfinger', 'panda_rightfinger',
                  'panda_link7', 'panda_link8'):
        ET.SubElement(srdf, 'disable_collisions',
                      link1='suction_cup', link2=other, reason='Adjacent')
    return ET.tostring(srdf, encoding='unicode')


def generate_launch_description():
    urdf, arm, hand = load_urdf()
    config = (MoveItConfigsBuilder('moveit_resources_panda')
              .robot_description(file_path='config/panda.urdf.xacro')
              .robot_description_semantic(file_path='config/panda.srdf')
              .planning_pipelines(pipelines=['ompl'])
              .to_moveit_configs())
    params = config.to_dict()

    def controller(joints):
        return {'type': 'FollowJointTrajectory', 'action_ns': 'follow_joint_trajectory',
                'default': True, 'joints': joints}

    params.update({
        'robot_description': urdf,
        'robot_description_semantic': build_srdf(),
        'moveit_controller_manager':
            'moveit_simple_controller_manager/MoveItSimpleControllerManager',
        'moveit_simple_controller_manager': {
            'controller_names': ['panda_arm_controller', 'panda_hand_controller'],
            'panda_arm_controller': controller(arm),
            'panda_hand_controller': controller(hand),
        },
        'use_sim_time': True,
    })

    rviz_config = os.path.join(
        get_package_share_directory('moveit_resources_panda_moveit_config'),
        'launch', 'moveit.rviz')

    return LaunchDescription([
        Node(package='moveit_ros_move_group', executable='move_group',
             output='screen', parameters=[params]),
    ])
