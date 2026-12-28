#!/usr/bin/env python3
import os
import subprocess
import numpy as np
import yaml
from PIL import Image
from ament_index_python.packages import get_package_share_directory

CLEARANCE = 1.0            # metres of free space around the robot
PREFERRED = (-8.0, 0.0)    # pick the clear spot closest to this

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
            x, y = ox + col * res, oy + row * res
            d = (x - PREFERRED[0]) ** 2 + (y - PREFERRED[1]) ** 2
            spots.append((d, x, y))

if not spots:
    raise SystemExit('No clear spot found, lower CLEARANCE')
_, x, y = min(spots)
print(f'SPAWN x={x:.2f} y={y:.2f}')

model = os.path.expanduser('~/warehouse_ws/models/husky_cargo/model.sdf')
subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-file', model,
                '-name', 'husky', '-x', f'{x:.2f}', '-y', f'{y:.2f}',
                '-z', '0.15'], check=True)
