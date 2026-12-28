#!/usr/bin/env python3
from pathlib import Path
import xml.etree.ElementTree as ET

path = Path.home() / 'warehouse_ws/models/husky_cargo/model.sdf'
tree = ET.parse(path)
model = tree.getroot().find('model')

# Remove old plugins and the camera gimbal
for plugin in model.findall('plugin'):
    model.remove(plugin)
for joint in model.findall('joint'):
    if joint.get('name') in ('pan_gimbal_joint', 'tilt_gimbal_joint'):
        model.remove(joint)
for link in model.findall('link'):
    if link.get('name') in ('pan_gimbal_link', 'tilt_gimbal_link'):
        model.remove(link)

def put(parent, tag, text):
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = str(text)

# Keep only the 2D lidar and IMU
for link in model.findall('link'):
    for s in link.findall('sensor'):
        name = s.get('name')
        if name == 'planar_laser':
            s.set('type', 'gpu_lidar')
            put(s, 'topic', 'scan')
            put(s, 'gz_frame_id', 'laser')
            put(s, 'always_on', 1)
            h = s.find('lidar/scan/horizontal')
            put(h, 'samples', 360)
            put(h, 'min_angle', -1.5708)   # front 180 deg, avoids seeing itself
            put(h, 'max_angle', 1.5708)
        elif name == 'imu_sensor':
            put(s, 'topic', 'imu')
            put(s, 'gz_frame_id', 'imu_link')
        else:
            link.remove(s)

drive = ET.SubElement(model, 'plugin', filename='gz-sim-diff-drive-system',
                      name='gz::sim::systems::DiffDrive')
for tag, val in [('left_joint', 'front_left_wheel_joint'),
                 ('left_joint', 'rear_left_wheel_joint'),
                 ('right_joint', 'front_right_wheel_joint'),
                 ('right_joint', 'rear_right_wheel_joint')]:
    ET.SubElement(drive, tag).text = val
for tag, val in [('wheel_separation', 0.5708), ('wheel_radius', 0.1651),
                 ('topic', 'cmd_vel'), ('odom_topic', 'odom'),
                 ('tf_topic', 'tf'), ('frame_id', 'odom'),
                 ('child_frame_id', 'base_link'), ('odom_publish_frequency', 30)]:
    put(drive, tag, val)

js = ET.SubElement(model, 'plugin', filename='gz-sim-joint-state-publisher-system',
                   name='gz::sim::systems::JointStatePublisher')
put(js, 'topic', 'joint_states')

tree.write(path, encoding='utf-8', xml_declaration=True)
print('written', path)
