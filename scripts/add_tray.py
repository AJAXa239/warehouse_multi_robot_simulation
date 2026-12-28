#!/usr/bin/env python3
import shutil
from pathlib import Path
import xml.etree.ElementTree as ET

path = Path.home() / 'warehouse_ws/models/husky_cargo/model.sdf'
shutil.copy(path, path.with_suffix('.sdf.before_tray'))
tree = ET.parse(path)
link = tree.getroot().find("model/link[@name='base_link']")

REMOVE = ('camera', 'velodyne', 'sensor_tower', 'computer_block', 'user_rail', 'tray')
for tag in ('visual', 'collision'):
    for e in link.findall(tag):
        if any(word in e.get('name') for word in REMOVE):
            link.remove(e)

# name: (x, y, z, size). Floor top is 0.2575 above base_link
PARTS = {
    'floor': (0, 0, 0.2525, '0.35 0.23 0.01'),
    'front': (0.17, 0, 0.2775, '0.01 0.23 0.04'),
    'back': (-0.17, 0, 0.2775, '0.01 0.23 0.04'),
    'left': (0, 0.11, 0.2775, '0.33 0.01 0.04'),
    'right': (0, -0.11, 0.2775, '0.33 0.01 0.04'),
}
for name, (x, y, z, size) in PARTS.items():
    for tag in ('visual', 'collision'):
        e = ET.SubElement(link, tag, name=f'tray_{name}_{tag}')
        ET.SubElement(e, 'pose').text = f'{x} {y} {z} 0 0 0'
        ET.SubElement(ET.SubElement(ET.SubElement(e, 'geometry'), 'box'), 'size').text = size

tree.write(path, encoding='utf-8', xml_declaration=True)
print('tray added')
