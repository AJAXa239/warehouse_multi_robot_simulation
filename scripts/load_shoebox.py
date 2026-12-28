#!/usr/bin/env python3
import math
import subprocess
import time
import rclpy
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene
from shape_msgs.msg import SolidPrimitive
from load_cargo import ARM, DECK, TABLE, TABLE_H, Loader, husky_pose, pose, spawn

SIZE = (0.30, 0.20, 0.12)
TOOL = 0.17          # panda_link8 to suction cup tip
HIGH = 0.85


def spawn_box():
    geo = '<geometry><box><size>{} {} {}</size></box></geometry>'.format(*SIZE)
    sdf = ('<sdf version="1.9"><model name="cargo"><link name="link">'
           '<inertial><mass>0.3</mass><inertia><ixx>0.0014</ixx><iyy>0.0026</iyy>'
           '<izz>0.0033</izz></inertia></inertial>'
           f'<collision name="c">{geo}</collision><visual name="v">{geo}'
           '<material><ambient>0.6 0.4 0.2 1</ambient><diffuse>0.6 0.4 0.2 1</diffuse>'
           '</material></visual></link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', 'cargo',
                    '-x', str(TABLE[0]), '-y', str(TABLE[1]),
                    '-z', str(TABLE_H + SIZE[2] / 2 + 0.001)], check=True)


def suction(command):
    subprocess.run(['gz', 'topic', '-t', f'/suction/{command}',
                    '-m', 'gz.msgs.Empty', '-p', ' '], check=True)
    time.sleep(1)


def scene_box(node, attach):
    obj = CollisionObject(id='cargo_box')
    obj.header.frame_id = 'world'
    aco = AttachedCollisionObject(link_name='panda_link8', touch_links=['suction_cup'])
    scene = PlanningScene(is_diff=True)
    scene.robot_state.is_diff = True
    if attach:
        p = pose(*TABLE, TABLE_H + SIZE[2] / 2)
        p.orientation.x = p.orientation.y = 0.0
        p.orientation.w = 1.0
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(SIZE))]
        obj.primitive_poses = [p]
        obj.operation = CollisionObject.ADD
    else:
        obj.operation = CollisionObject.REMOVE
    aco.object = obj
    scene.robot_state.attached_collision_objects = [aco]
    node.call(node.scene, ApplyPlanningScene.Request(scene=scene))
    if not attach:
        gone = PlanningScene(is_diff=True)
        gone.world.collision_objects = [obj]
        node.call(node.scene, ApplyPlanningScene.Request(scene=gone))


def main():
    hx, hy, hz, yaw = husky_pose()
    floor = hz + DECK
    reach = math.hypot(hx - ARM[0], hy - ARM[1])
    print(f'tray at ({hx:.2f}, {hy:.2f}), reach {reach:.2f} m')
    if reach > 0.8:
        raise SystemExit('Husky is out of reach, run dock.py')

    spawn('load_table', *TABLE, TABLE_H / 2, f'0.36 0.26 {TABLE_H}', True)
    spawn_box()
    suction('detach')
    subprocess.run(['gz', 'topic', '-t', '/suction2/detach', '-m', 'gz.msgs.Empty',
                    '-p', ' '], check=True)

    rclpy.init()
    n = Loader()
    n.add_box('table', *TABLE, TABLE_H / 2, (0.36, 0.26, TABLE_H))
    n.add_box('husky', hx, hy, (floor - 0.01) / 2, (0.99, 0.58, floor - 0.01), yaw)

    pick_z = TABLE_H + SIZE[2] + TOOL + 0.002
    place_z = floor + SIZE[2] + TOOL + 0.005
    steps = [
        ('above box', lambda: n.go(pose(*TABLE, pick_z + 0.1))),
        ('down', lambda: n.line(pose(*TABLE, pick_z))),
        ('suction on', lambda: (suction('attach'), scene_box(n, True))),
        ('lift', lambda: n.line(pose(*TABLE, HIGH))),
        ('above tray', lambda: n.go(pose(hx, hy, HIGH))),
        ('lower', lambda: n.line(pose(hx, hy, place_z))),
        ('suction off', lambda: (suction('detach'), scene_box(n, False))),
        ('retreat', lambda: n.line(pose(hx, hy, HIGH))),
    ]
    for name, step in steps:
        print(name, flush=True)
        step()
    print('SHOEBOX LOADED')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
