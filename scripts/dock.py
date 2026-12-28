#!/usr/bin/env python3
"""Simulated docking: snap the Husky (and any box on it) to a station."""
import math
import subprocess
import sys
import time
from load_cargo import husky_pose
from unload_shoebox import model_pose

STATIONS = {'load': (4.97, 13.65), 'unload': (12.29, -17.85)}


def gz(service, reqtype, req):
    subprocess.run(['gz', 'service', '-s', f'/world/warehouse/{service}',
                    '--reqtype', reqtype, '--reptype', 'gz.msgs.Boolean',
                    '--timeout', '10000', '--req', req], check=True)


def set_pose(name, x, y, z, yaw):
    gz('set_pose', 'gz.msgs.Pose',
       f'name: "{name}", position: {{x: {x}, y: {y}, z: {z}}}, '
       f'orientation: {{z: {math.sin(yaw / 2)}, w: {math.cos(yaw / 2)}}}')


def main():
    station = sys.argv[1] if len(sys.argv) > 1 else 'load'
    tx, ty = STATIONS[station]
    hx, hy, _, hyaw = husky_pose()

    box = None
    if station == 'unload':
        (bx, by, bz), byaw = model_pose('cargo')
        dx, dy = bx - hx, by - hy
        if math.hypot(dx, dy) > 0.3 or bz < 0.3:
            raise SystemExit('The box is not on the Husky')
        box = (math.cos(hyaw) * dx + math.sin(hyaw) * dy,
               -math.sin(hyaw) * dx + math.cos(hyaw) * dy, bz, byaw - hyaw)

    gz('control', 'gz.msgs.WorldControl', 'pause: true')
    try:
        set_pose('husky', tx, ty, 0.14, 0.0)
        if box:
            set_pose('cargo', tx + box[0], ty + box[1], box[2] + 0.01, box[3])
    finally:
        gz('control', 'gz.msgs.WorldControl', 'pause: false')

    time.sleep(3)
    x, y, _, yaw = husky_pose()
    print(f'DOCKED at {station} ({x:.2f}, {y:.2f}), heading {math.degrees(yaw):.1f} deg')


if __name__ == '__main__':
    main()
