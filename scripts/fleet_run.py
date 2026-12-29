#!/usr/bin/env python3
"""fleet_run.py runs all robots; fleet_run.py husky1 is one robot's worker."""
import fcntl
import math
import os
import shutil
import subprocess
import sys
import time
import numpy as np
import rclpy
import yaml
from PIL import Image
from ament_index_python.packages import get_package_share_directory
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

import load_cargo
import load_shoebox
import unload_shoebox
from dock import gz, set_pose
from go_to_station import make_pose

ROBOTS = ['husky1', 'husky2', 'husky3']
STATE = '/tmp/fleet'
LOAD, UNLOAD = (4.97, 13.65), (12.29, -17.85)
APPROACH_LOAD, APPROACH_UNLOAD = (3.17, 13.65), (10.49, -17.85)
SIZE, TOOL, HIGH = load_shoebox.SIZE, load_shoebox.TOOL, load_shoebox.HIGH
TABLE_H, DECK, pose = load_cargo.TABLE_H, load_cargo.DECK, load_cargo.pose


def clear_spot(want):
    maps = os.path.join(get_package_share_directory('nav2_bringup'), 'maps')
    with open(os.path.join(maps, 'warehouse.yaml')) as f:
        info = yaml.safe_load(f)
    free = np.array(Image.open(os.path.join(maps, info['image'])).convert('L'))[::-1] > 250
    res, (ox, oy) = info['resolution'], info['origin'][:2]
    r = int(0.9 / res)
    spots = [(ox + c * res, oy + w * res)
             for w in range(r, free.shape[0] - r, 4)
             for c in range(r, free.shape[1] - r, 4)
             if free[w - r:w + r + 1, c - r:c + r + 1].all()]
    x, y = min(spots, key=lambda s: math.dist(s, want))
    return float(x), float(y)


def lock(name):
    handle = open(f'{STATE}/{name}.lock', 'w')
    began = time.time()
    fcntl.flock(handle, fcntl.LOCK_EX)
    if name != 'world':
        say(sys.argv[1], f'waited {time.time() - began:.0f} s for {name}')
    return handle


def say(ns, text):
    print(f'[{ns}] {text}', flush=True)
    folder = os.path.expanduser('~/warehouse_ws/results')
    os.makedirs(folder, exist_ok=True)
    with open(f'{folder}/events.csv', 'a') as f:
        f.write(f'{time.time():.1f},{ns},"{text}"\n')


def drive(nav, ns, goal, release=None):
    """Drive to goal. release=(lock, station) frees the lock once 2.5 m away."""
    say(ns, f'driving to ({goal[0]:.1f}, {goal[1]:.1f})')
    for attempt in range(3):
        nav.goToPose(make_pose(goal[0], goal[1], 0.0))
        while not nav.isTaskComplete():
            fb = nav.getFeedback()
            if release and fb:
                p = fb.current_pose.pose.position
                if math.dist((p.x, p.y), release[1]) > 2.5:
                    release[0].close()
                    release = None
        if nav.getResult() == TaskResult.SUCCEEDED:
            if release:
                release[0].close()
            return
        say(ns, f'navigation failed, retry {attempt + 1}')
        time.sleep(5)
    raise SystemExit(f'{ns}: could not reach {goal}')


def robot_pose(name):
    xyz, yaw = unload_shoebox.model_pose(name)
    return xyz[0], xyz[1], xyz[2], yaw


def dock(ns, station, box=None):
    """Simulated docking, moves the box together with the robot."""
    error = math.dist(robot_pose(ns)[:2], station)
    say(ns, f'docking error {error:.2f} m')
    world = lock('world')
    rel = None
    if box:
        hx, hy, _, hyaw = robot_pose(ns)
        bx, by, bz, byaw = robot_pose(box)
        dx, dy = bx - hx, by - hy
        if math.hypot(dx, dy) > 0.3 or bz < 0.3:
            raise SystemExit(f'{ns}: box is not on the robot')
        rel = (math.cos(hyaw) * dx + math.sin(hyaw) * dy,
               -math.sin(hyaw) * dx + math.cos(hyaw) * dy, bz, byaw - hyaw)
    gz('control', 'gz.msgs.WorldControl', 'pause: true')
    try:
        set_pose(ns, station[0], station[1], 0.14, 0.0)
        if rel:
            set_pose(box, station[0] + rel[0], station[1] + rel[1], rel[2] + 0.01, rel[3])
    finally:
        gz('control', 'gz.msgs.WorldControl', 'pause: false')
    time.sleep(3)
    world.close()


def suction(arm, box, command):
    subprocess.run(['gz', 'topic', '-t', f'/{arm}/{box}/{command}',
                    '-m', 'gz.msgs.Empty', '-p', ' '], check=True)
    time.sleep(1)


def exists(name):
    out = subprocess.run(['gz', 'model', '--list'], capture_output=True, text=True).stdout
    return name in out.split()


def spawn_box(name, x, y):
    geo = '<geometry><box><size>{} {} {}</size></box></geometry>'.format(*SIZE)
    sdf = (f'<sdf version="1.9"><model name="{name}"><link name="link">'
           '<inertial><mass>0.3</mass><inertia><ixx>0.0014</ixx><iyy>0.0026</iyy>'
           '<izz>0.0033</izz></inertia></inertial>'
           f'<collision name="c">{geo}</collision><visual name="v">{geo}'
           '<material><ambient>0.6 0.4 0.2 1</ambient><diffuse>0.6 0.4 0.2 1</diffuse>'
           '</material></visual></link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', name,
                    '-x', str(x), '-y', str(y),
                    '-z', str(TABLE_H + SIZE[2] / 2 + 0.001)], check=True)
    time.sleep(1)
    for arm in ('suction', 'suction2'):
        suction(arm, name, 'detach')


def move_box(arm, table, pick, pick_top, place_top, on_attach, on_detach, box):
    """Pick a box at `pick` and put it down at `place_top`."""
    px, py = pick
    tx, ty, floor = place_top
    pz = pick_top + TOOL + 0.002
    arm.go(pose(px, py, pz + 0.1))
    arm.line(pose(px, py, pz))
    suction(table, box, 'attach')
    on_attach()
    arm.line(pose(px, py, HIGH))
    arm.go(pose(tx, ty, HIGH))
    arm.line(pose(tx, ty, floor + SIZE[2] + TOOL + 0.005))
    suction(table, box, 'detach')
    on_detach()
    arm.line(pose(tx, ty, HIGH))


def load(ns, box):
    table = load_shoebox.TABLE
    hx, hy, hz, yaw = robot_pose(ns)
    floor = hz + DECK
    if not exists('load_table'):
        load_cargo.spawn('load_table', *table, TABLE_H / 2, f'0.36 0.26 {TABLE_H}', True)
    if exists(box):
        set_pose(box, *table, TABLE_H + SIZE[2] / 2 + 0.001, 0.0)
    else:
        spawn_box(box, *table)
    arm = load_cargo.Loader()
    arm.add_box('table', *table, TABLE_H / 2, (0.36, 0.26, TABLE_H))
    arm.add_box('husky', hx, hy, (floor - 0.01) / 2, (0.99, 0.58, floor - 0.01), yaw)
    move_box(arm, 'suction', table, TABLE_H + SIZE[2], (hx, hy, floor),
             lambda: load_shoebox.scene_box(arm, True),
             lambda: load_shoebox.scene_box(arm, False), box)
    arm.destroy_node()


def unload(ns, box, index):
    table = unload_shoebox.TABLE
    hx, hy, hz, hyaw = robot_pose(ns)
    bx, by, bz, byaw = robot_pose(box)
    floor = hz + DECK
    if not exists('unload_table'):
        load_cargo.spawn('unload_table', *table, TABLE_H / 2, f'0.36 0.26 {TABLE_H}', True)
    arm = unload_shoebox.Unloader()
    arm.add_box('table', *table, TABLE_H / 2, (0.36, 0.26, TABLE_H))
    arm.add_box('husky', hx, hy, (floor - 0.01) / 2, (0.99, 0.58, floor - 0.01), hyaw)
    move_box(arm, 'suction2', (bx, by), bz + SIZE[2] / 2, (*table, TABLE_H),
             lambda: arm.carry((bx, by, bz), byaw, True),
             lambda: arm.carry(None, 0.0, False), box)
    arm.destroy_node()
    # clear the table for the next robot
    ax, ay = unload_shoebox.ARM
    set_pose(box, ax - 0.4 + 0.4 * index, ay + 0.75, SIZE[2] / 2 + 0.01, 0.0)


def worker(ns):
    index = ROBOTS.index(ns)
    box = f'cargo_{ns}'
    with open(os.path.expanduser('~/warehouse_ws/homes.yaml')) as f:
        home = yaml.safe_load(f)[ns]
    wait_load, wait_unload = clear_spot((2.0, 12.3)), clear_spot((9.5, -19.5))

    if index:
        while not os.path.exists(f'{STATE}/loading_{ROBOTS[index - 1]}'):
            time.sleep(1)

    rclpy.init()
    nav = BasicNavigator(namespace=ns)

    queue = lock('load_wait')
    if index:
        drive(nav, ns, wait_load)
    station = lock('load')
    queue.close()
    drive(nav, ns, APPROACH_LOAD)
    drive(nav, ns, LOAD)
    dock(ns, LOAD)
    open(f'{STATE}/loading_{ns}', 'w').close()
    say(ns, 'loading')
    load(ns, box)

    queue = lock('unload_wait')
    drive(nav, ns, wait_unload, release=(station, LOAD))
    station = lock('unload')
    queue.close()
    drive(nav, ns, APPROACH_UNLOAD)
    drive(nav, ns, UNLOAD)
    dock(ns, UNLOAD, box)
    say(ns, 'unloading')
    unload(ns, box, index)

    drive(nav, ns, (home['x'], home['y']), release=(station, UNLOAD))
    say(ns, 'DELIVERY COMPLETE')
    rclpy.shutdown()


def main():
    shutil.rmtree(STATE, ignore_errors=True)
    os.makedirs(STATE)
    start = time.time()
    procs = [subprocess.Popen([sys.executable, __file__, ns]) for ns in ROBOTS]
    try:
        while any(p.poll() is None for p in procs):
            if any(p.poll() not in (None, 0) for p in procs):
                print('A robot failed, stopping the others')
                break
            time.sleep(1)
        else:
            print(f'Finished in {time.time() - start:.0f} s')
    finally:
        for p in procs:
            if p.poll() is None:
                p.terminate()


if __name__ == '__main__':
    worker(sys.argv[1]) if len(sys.argv) > 1 else main()
