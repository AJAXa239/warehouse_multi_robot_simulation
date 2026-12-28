#!/usr/bin/env python3
import xml.etree.ElementTree as ET

PATH = '/tmp/warehouse.sdf'


def put(parent, tag, text):
    el = parent.find(tag)
    if el is None:
        el = ET.SubElement(parent, tag)
    el.text = text


tree = ET.parse(PATH)
root = tree.getroot()

# keep only directional lights, without shadows
for parent in list(root.iter()):
    for light in parent.findall('light'):
        if light.get('type') == 'directional':
            put(light, 'cast_shadows', 'false')
        else:
            parent.remove(light)

world = root.find('world')
scene = world.find('scene')
if scene is None:
    scene = ET.SubElement(world, 'scene')
put(scene, 'shadows', 'false')
put(scene, 'ambient', '0.8 0.8 0.8 1')

for plugin in root.iter('plugin'):
    if 'Sensors' in plugin.get('name', ''):
        put(plugin, 'render_engine', 'ogre2')

tree.write(PATH, encoding='utf-8', xml_declaration=True)
print('world lightened')
