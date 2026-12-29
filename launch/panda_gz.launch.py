import os
import xml.etree.ElementTree as ET
import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import ExecuteProcess, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch_ros.actions import Node
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.parameter_descriptions import ParameterValue

PEDESTAL = 0.4
BASE_X, BASE_Y = 4.97, 14.30   # load station arm, map frame
ARM = [f'panda_joint{i}' for i in range(1, 8)]
HAND = ['panda_finger_joint1', 'panda_finger_joint2']
HOME = dict(zip(ARM + HAND, [0.0, -0.785, 0.0, -2.356, 0.0, 1.571, 0.785, 0.035, 0.035]))
MASS = {'panda_link0': 4.0, 'panda_link1': 3.0, 'panda_link2': 3.0, 'panda_link3': 3.0,
        'panda_link4': 3.0, 'panda_link5': 2.5, 'panda_link6': 1.7, 'panda_link7': 0.8,
        'panda_hand': 0.7, 'panda_leftfinger': 0.05, 'panda_rightfinger': 0.05}
CONTROLLERS = '/tmp/panda_controllers.yaml'


def write_controllers():
    def jtc(joints):
        return {'ros__parameters': {'joints': joints, 'command_interfaces': ['position'],
                                    'state_interfaces': ['position', 'velocity']}}
    data = {
        'controller_manager': {'ros__parameters': {
            'update_rate': 100,
            'joint_state_broadcaster': {'type': 'joint_state_broadcaster/JointStateBroadcaster'},
            'panda_arm_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'},
            'panda_hand_controller': {'type': 'joint_trajectory_controller/JointTrajectoryController'},
        }},
        'panda_arm_controller': jtc(ARM),
        'panda_hand_controller': jtc(HAND),
    }
    with open(CONTROLLERS, 'w') as f:
        yaml.safe_dump(data, f)


def build_urdf():
    share = get_package_share_directory('moveit_resources_panda_description')
    robot = ET.parse(os.path.join(share, 'urdf', 'panda.urdf')).getroot()

    for tag in robot.findall('ros2_control') + robot.findall('gazebo'):
        robot.remove(tag)
    for joint in robot.findall('joint'):
        for mimic in joint.findall('mimic'):
            joint.remove(mimic)

    cup = ET.SubElement(robot, 'link', name='suction_cup')
    for tag in ('visual', 'collision'):
        e = ET.SubElement(cup, tag)
        ET.SubElement(e, 'origin', xyz='0 0 0.118')
        ET.SubElement(ET.SubElement(e, 'geometry'), 'cylinder', radius='0.02', length='0.104')
    j = ET.SubElement(robot, 'joint', name='suction_joint', type='fixed')
    ET.SubElement(j, 'parent', link='panda_link8')
    ET.SubElement(j, 'child', link='suction_cup')

    for link in robot.findall('link'):
        if link.get('name') == 'world':
            continue
        m = MASS.get(link.get('name'), 0.01)
        inertial = ET.SubElement(link, 'inertial')
        ET.SubElement(inertial, 'mass', value=str(m))
        i = str(m * 0.01)
        ET.SubElement(inertial, 'inertia', ixx=i, iyy=i, izz=i, ixy='0', ixz='0', iyz='0')

    ET.SubElement(robot, 'link', name='world')
    pedestal = ET.SubElement(robot, 'link', name='pedestal')
    for tag in ('visual', 'collision'):
        e = ET.SubElement(pedestal, tag)
        ET.SubElement(e, 'origin', xyz=f'0 0 {PEDESTAL / 2}')
        ET.SubElement(ET.SubElement(e, 'geometry'), 'box', size=f'0.3 0.3 {PEDESTAL}')
    inertial = ET.SubElement(pedestal, 'inertial')
    ET.SubElement(inertial, 'mass', value='20')
    ET.SubElement(inertial, 'inertia', ixx='0.4', iyy='0.4', izz='0.3', ixy='0', ixz='0', iyz='0')

    def fixed(name, parent, child, z):
        j = ET.SubElement(robot, 'joint', name=name, type='fixed')
        ET.SubElement(j, 'parent', link=parent)
        ET.SubElement(j, 'child', link=child)
        xy = f'{BASE_X} {BASE_Y}' if parent == 'world' else '0 0'
        ET.SubElement(j, 'origin', xyz=f'{xy} {z}', rpy='0 0 0')

    fixed('pedestal_joint', 'world', 'pedestal', 0.0)
    fixed('mount_joint', 'pedestal', 'panda_link0', PEDESTAL)

    control = ET.SubElement(robot, 'ros2_control', name='panda_gz', type='system')
    hw = ET.SubElement(control, 'hardware')
    ET.SubElement(hw, 'plugin').text = 'gz_ros2_control/GazeboSimSystem'
    for name in ARM + HAND:
        j = ET.SubElement(control, 'joint', name=name)
        ET.SubElement(j, 'command_interface', name='position')
        pos = ET.SubElement(j, 'state_interface', name='position')
        ET.SubElement(pos, 'param', name='initial_value').text = str(HOME[name])
        ET.SubElement(j, 'state_interface', name='velocity')

    gz = ET.SubElement(robot, 'gazebo')
    plugin = ET.SubElement(gz, 'plugin', filename='gz_ros2_control-system',
                           name='gz_ros2_control::GazeboSimROS2ControlPlugin')
    ET.SubElement(plugin, 'parameters').text = CONTROLLERS

    extra = ET.SubElement(robot, 'gazebo')
    for box in ('cargo_husky1', 'cargo_husky2', 'cargo_husky3'):
        dj = ET.SubElement(extra, 'plugin', filename='gz-sim-detachable-joint-system',
                           name='gz::sim::systems::DetachableJoint')
        for key, value in [('parent_link', 'panda_link7'), ('child_model', box),
                           ('child_link', 'link'),
                           ('attach_topic', f'/suction/{box}/attach'),
                           ('detach_topic', f'/suction/{box}/detach')]:
            ET.SubElement(dj, key).text = value

    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    write_controllers()
    urdf = build_urdf()

    spawn = Node(package='ros_gz_sim', executable='create',
                 arguments=['-string', urdf, '-name', 'panda'])
    spawners = Node(package='controller_manager', executable='spawner',
                    arguments=['joint_state_broadcaster', 'panda_arm_controller',
                               'panda_hand_controller',
                               '--controller-manager-timeout', '120'])

    return LaunchDescription([
        ExecuteProcess(cmd=['gz', 'sim', '-r', *(['-s'] if os.environ.get('HEADLESS') == '1' else []), *(['-s'] if os.environ.get('HEADLESS') == '1' else []), '/tmp/warehouse.sdf'], output='screen',
                       additional_env={'GZ_SIM_RESOURCE_PATH': '/opt/ros/jazzy/share:'
                       '/opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds',
                                       'GZ_SIM_SYSTEM_PLUGIN_PATH': '/opt/ros/jazzy/lib'}),
        Node(package='ros_gz_bridge', executable='parameter_bridge',
             arguments=['/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock']),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': ParameterValue(urdf, value_type=str),
                          'use_sim_time': True}]),
        spawn,
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.expanduser('~/warehouse_ws/launch/panda_moveit.launch.py'))),
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[spawners])),
    ])
