#!/usr/bin/env python3
from pathlib import Path
import xml.etree.ElementTree as ET

ws = Path.home() / 'warehouse_ws'


def insert_before(path, marker, block, done):
    text = path.read_text()
    if done in text:
        return
    if marker not in text:
        raise SystemExit(f'{path.name}: marker not found')
    path.write_text(text.replace(marker, block + marker, 1))


TOOL = """    cup = ET.SubElement(robot, 'link', name='suction_cup')
    for tag in ('visual', 'collision'):
        e = ET.SubElement(cup, tag)
        ET.SubElement(e, 'origin', xyz='0 0 0.118')
        ET.SubElement(ET.SubElement(e, 'geometry'), 'cylinder', radius='0.02', length='0.104')
    j = ET.SubElement(robot, 'joint', name='suction_joint', type='fixed')
    ET.SubElement(j, 'parent', link='panda_link8')
    ET.SubElement(j, 'child', link='suction_cup')

"""

PLUGIN = """    extra = ET.SubElement(robot, 'gazebo')
    dj = ET.SubElement(extra, 'plugin', filename='gz-sim-detachable-joint-system',
                       name='gz::sim::systems::DetachableJoint')
    for key, value in [('parent_link', 'panda_link7'), ('child_model', 'cargo'),
                       ('child_link', 'link'), ('attach_topic', '/suction/attach'),
                       ('detach_topic', '/suction/detach')]:
        ET.SubElement(dj, key).text = value

"""

SRDF = """    for other in ('panda_hand', 'panda_leftfinger', 'panda_rightfinger',
                  'panda_link7', 'panda_link8'):
        ET.SubElement(srdf, 'disable_collisions',
                      link1='suction_cup', link2=other, reason='Adjacent')
"""

gz = ws / 'launch/panda_gz.launch.py'
insert_before(gz, "    for link in robot.findall('link'):", TOOL, 'suction_cup')
insert_before(gz, "    return ET.tostring(robot, encoding='unicode')", PLUGIN, 'DetachableJoint')
insert_before(ws / 'launch/panda_moveit.launch.py',
              "    return ET.tostring(srdf, encoding='unicode')", SRDF, 'suction_cup')

# bigger tray: inner size 0.34 x 0.24
model = ws / 'models/husky_cargo/model.sdf'
tree = ET.parse(model)
link = tree.getroot().find("model/link[@name='base_link']")
for tag in ('visual', 'collision'):
    for e in link.findall(tag):
        if e.get('name').startswith('tray_'):
            link.remove(e)
PARTS = {'floor': (0, 0, 0.2525, '0.36 0.26 0.01'),
         'front': (0.175, 0, 0.2775, '0.01 0.26 0.04'),
         'back': (-0.175, 0, 0.2775, '0.01 0.26 0.04'),
         'left': (0, 0.125, 0.2775, '0.34 0.01 0.04'),
         'right': (0, -0.125, 0.2775, '0.34 0.01 0.04')}
for name, (x, y, z, size) in PARTS.items():
    for tag in ('visual', 'collision'):
        e = ET.SubElement(link, tag, name=f'tray_{name}_{tag}')
        ET.SubElement(e, 'pose').text = f'{x} {y} {z} 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(e, 'geometry'), 'box'), 'size').text = size
tree.write(model, encoding='utf-8', xml_declaration=True)
print('suction cup and tray ready')
