#!/usr/bin/env python3
import os
import subprocess
import xml.etree.ElementTree as ET
import numpy as np
import yaml
from PIL import Image
from ament_index_python.packages import get_package_share_directory

ROBOTS = ['husky1', 'husky2', 'husky3']
CLEARANCE = 1.0            # metres of free space around each robot
SPACING = 2.5              # metres between robots
PREFERRED = (-8.0, 0.0)

MODEL_DIR = os.path.expanduser('~/warehouse_ws/models/husky_cargo')


def find_spawns():
    maps = os.path.join(get_package_share_directory('nav2_bringup'), 'maps')
    with open(os.path.join(maps, 'warehouse.yaml')) as f:
        info = yaml.safe_load(f)
    img = np.array(Image.open(os.path.join(maps, info['image'])).convert('L'))
    res = info['resolution']
    ox, oy = info['origin'][:2]
    free = img[::-1] > 250
    r = int(CLEARANCE / res)
    spots = []
    for row in range(r, free.shape[0] - r, 4):
        for col in range(r, free.shape[1] - r, 4):
            if free[row - r:row + r + 1, col - r:col + r + 1].all():
                spots.append((ox + col * res, oy + row * res))
    spots.sort(key=lambda s: (s[0] - PREFERRED[0]) ** 2 + (s[1] - PREFERRED[1]) ** 2)

    chosen = []
    for x, y in spots:
        if all((x - a) ** 2 + (y - b) ** 2 >= SPACING ** 2 for a, b in chosen):
            chosen.append((x, y))
        if len(chosen) == len(ROBOTS):
            return chosen
    raise SystemExit('Not enough clear spots')


def make_model(ns):
    tree = ET.parse(os.path.join(MODEL_DIR, 'model.sdf'))
    model = tree.getroot().find('model')
    model.set('name', ns)
    for el in model.iter():
        if el.tag in ('topic', 'odom_topic', 'tf_topic'):
            el.text = f'/{ns}/{el.text.strip().split("/")[-1]}'
    path = os.path.join(MODEL_DIR, f'model-{ns}.sdf')
    tree.write(path, encoding='utf-8', xml_declaration=True)
    return path


spawns = {}
for ns, (x, y) in [(n, (h['x'], h['y'])) for n, h in yaml.safe_load(
        open(os.path.expanduser('~/warehouse_ws/homes.yaml'))).items()]:
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', make_model(ns),
                    '-name', ns, '-x', f'{x:.2f}', '-y', f'{y:.2f}', '-z', '0.15'],
                   check=True)
    spawns[ns] = {'x': round(float(x), 2), 'y': round(float(y), 2)}

with open(os.path.expanduser('~/warehouse_ws/spawns.yaml'), 'w') as f:
    yaml.safe_dump(spawns, f)
print(spawns)
