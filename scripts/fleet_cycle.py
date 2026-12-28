#!/usr/bin/env python3
"""One delivery by one robot: home -> load -> unload -> home."""
import math
import os
import re
import subprocess
import sys
import rclpy
import yaml
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

import load_shoebox
import unload_shoebox
from dock import STATIONS, gz, set_pose
from go_to_station import make_pose

NS = sys.argv[1]
APPROACH = {'load': (3.17, 13.65)}
real_spawn, real_box = load_shoebox.spawn, load_shoebox.spawn_box


def models():
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    return re.findall(r'-\s+(\S+)', out)


def robot_pose():
    xyz, yaw = unload_shoebox.model_pose(NS)
    return xyz[0], xyz[1], xyz[2], yaw


def spawn_once(name, *args):
    if name not in models():
        real_spawn(name, *args)


def box_to_load_table():
    if 'cargo' not in models():
        real_box()
        return
    x, y = load_shoebox.TABLE
    set_pose('cargo', x, y, load_shoebox.TABLE_H + load_shoebox.SIZE[2] / 2 + 0.001, 0.0)


load_shoebox.husky_pose = unload_shoebox.husky_pose = robot_pose
load_shoebox.spawn = unload_shoebox.spawn = spawn_once
load_shoebox.spawn_box = box_to_load_table


def drive(goals, label):
    rclpy.init()
    nav = BasicNavigator(namespace=NS)
    for x, y in goals:
        nav.goToPose(make_pose(x, y, 0.0))
        while not nav.isTaskComplete():
            pass
        if nav.getResult() != TaskResult.SUCCEEDED:
            raise SystemExit(f'{NS}: could not reach {label}')
    print(f'{NS}: reached {label}', flush=True)
    nav.destroy_node()
    rclpy.shutdown()


def dock(station):
    """Simulated docking, moves the box together with the robot."""
    tx, ty = STATIONS[station]
    box = None
    if station == 'unload':
        hx, hy, _, hyaw = robot_pose()
        (bx, by, bz), byaw = unload_shoebox.model_pose('cargo')
        dx, dy = bx - hx, by - hy
        if math.hypot(dx, dy) > 0.3 or bz < 0.3:
            raise SystemExit(f'{NS}: box is not on the robot')
        box = (math.cos(hyaw) * dx + math.sin(hyaw) * dy,
               -math.sin(hyaw) * dx + math.cos(hyaw) * dy, bz, byaw - hyaw)
    gz('control', 'gz.msgs.WorldControl', 'pause: true')
    try:
        set_pose(NS, tx, ty, 0.14, 0.0)
        if box:
            set_pose('cargo', tx + box[0], ty + box[1], box[2] + 0.01, box[3])
    finally:
        gz('control', 'gz.msgs.WorldControl', 'pause: false')


with open(os.path.expanduser('~/warehouse_ws/homes.yaml')) as f:
    home = yaml.safe_load(f)[NS]

drive([APPROACH['load'], STATIONS['load']], 'load')
dock('load')
load_shoebox.main()
drive([STATIONS['unload']], 'unload')
dock('unload')
unload_shoebox.main()
drive([(home['x'], home['y'])], 'home')
print(f'{NS}: DELIVERY COMPLETE')
