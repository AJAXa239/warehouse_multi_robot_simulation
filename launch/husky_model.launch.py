import os
import xml.etree.ElementTree as ET
from launch import LaunchDescription
from launch_ros.actions import Node

BASE = os.path.expanduser('~/warehouse_ws/models/husky_cargo')


def mesh_path(uri):
    return 'file://' + os.path.join(BASE, 'meshes', uri.split('meshes/')[-1])


def build_urdf():
    model = ET.parse(os.path.join(BASE, 'model.sdf')).getroot().find('model')
    robot = ET.Element('robot', name='husky')
    links = {}

    for link in model.findall('link'):
        name = link.get('name')
        out = ET.SubElement(robot, 'link', name=name)
        links[name] = (link.findtext('pose') or '0 0 0 0 0 0').split()

        for vis in link.findall('visual'):
            geom = vis.find('geometry')
            if geom is None:
                continue
            v = ET.Element('visual')
            pose = (vis.findtext('pose') or '0 0 0 0 0 0').split()
            ET.SubElement(v, 'origin', xyz=' '.join(pose[:3]), rpy=' '.join(pose[3:]))
            g = ET.SubElement(v, 'geometry')

            if geom.find('mesh') is not None:
                uri = geom.findtext('mesh/uri').strip()
                scale = geom.findtext('mesh/scale') or '1 1 1'
                ET.SubElement(g, 'mesh', filename=mesh_path(uri), scale=scale)
                if uri.lower().endswith('.stl'):
                    m = ET.SubElement(v, 'material', name='grey')
                    ET.SubElement(m, 'color', rgba='0.3 0.3 0.3 1')
            elif geom.find('box') is not None:
                ET.SubElement(g, 'box', size=geom.findtext('box/size'))
            elif geom.find('cylinder') is not None:
                ET.SubElement(g, 'cylinder', radius=geom.findtext('cylinder/radius'),
                              length=geom.findtext('cylinder/length'))
            elif geom.find('sphere') is not None:
                ET.SubElement(g, 'sphere', radius=geom.findtext('sphere/radius'))
            else:
                continue
            out.append(v)

    for name, pose in links.items():
        if name == 'base_link':
            continue
        j = ET.SubElement(robot, 'joint', name=name + '_fixed', type='fixed')
        ET.SubElement(j, 'parent', link='base_link')
        ET.SubElement(j, 'child', link=name)
        ET.SubElement(j, 'origin', xyz=' '.join(pose[:3]), rpy=' '.join(pose[3:]))

    return ET.tostring(robot, encoding='unicode')


def generate_launch_description():
    return LaunchDescription([
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': build_urdf(), 'use_sim_time': True}]),
    ])
