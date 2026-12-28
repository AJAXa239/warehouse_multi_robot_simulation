#!/usr/bin/env python3
import math
import re
import subprocess
import rclpy
from rclpy.action import ActionClient
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import AttachedCollisionObject, CollisionObject, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from shape_msgs.msg import SolidPrimitive
from load_cargo import DECK, TABLE_H, Loader, husky_pose, pose, spawn
from load_shoebox import HIGH, SIZE, TOOL

ARM = (12.29, -17.15)
TABLE = (ARM[0] + 0.5, ARM[1])


def model_pose(name):
    out = subprocess.run(['gz', 'model', '-m', name, '-p'],
                         capture_output=True, text=True).stdout
    num = r'(-?[\d.]+(?:e-?\d+)?)'
    rows = re.findall(rf'\[{num} {num} {num}\]', out)
    if len(rows) < 2:
        raise SystemExit(f'Could not read the pose of {name}')
    return [float(v) for v in rows[-2]], float(rows[-1][2])


class Unloader(Loader):
    def __init__(self):
        super().__init__()
        self.move = ActionClient(self, MoveGroup, '/arm2/move_action')
        self.execute = ActionClient(self, ExecuteTrajectory, '/arm2/execute_trajectory')
        self.ik = self.create_client(GetPositionIK, '/arm2/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/arm2/compute_cartesian_path')
        self.scene = self.create_client(ApplyPlanningScene, '/arm2/apply_planning_scene')

    def carry(self, xyz, yaw, attach):
        obj = CollisionObject(id='cargo_box')
        obj.header.frame_id = 'world'
        if attach:
            p = pose(*xyz)
            p.orientation.x = p.orientation.y = 0.0
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(SIZE))]
            obj.primitive_poses = [p]
        else:
            obj.operation = CollisionObject.REMOVE
        scene = PlanningScene(is_diff=True)
        scene.robot_state.is_diff = True
        scene.robot_state.attached_collision_objects = [AttachedCollisionObject(
            link_name='panda_link8', touch_links=['suction_cup'], object=obj)]
        self.call(self.scene, ApplyPlanningScene.Request(scene=scene))


def main():
    suction_off = ['gz', 'topic', '-t', '/suction2/detach', '-m', 'gz.msgs.Empty', '-p', ' ']
    subprocess.run(suction_off, check=True)

    (bx, by, bz), byaw = model_pose('cargo')
    hx, hy, hz, hyaw = husky_pose()
    reach = math.hypot(bx - ARM[0], by - ARM[1])
    print(f'box at ({bx:.2f}, {by:.2f}), reach {reach:.2f} m')
    if reach > 0.8 or bz < 0.3:
        raise SystemExit('Box is out of reach or not on the Husky')

    spawn('unload_table', *TABLE, TABLE_H / 2, f'0.36 0.26 {TABLE_H}', True)

    rclpy.init()
    n = Unloader()
    floor = hz + DECK
    n.add_box('table', *TABLE, TABLE_H / 2, (0.36, 0.26, TABLE_H))
    n.add_box('husky', hx, hy, (floor - 0.01) / 2, (0.99, 0.58, floor - 0.01), hyaw)

    pick_z = bz + SIZE[2] / 2 + TOOL + 0.002
    place_z = TABLE_H + SIZE[2] + TOOL + 0.005
    steps = [
        ('above box', lambda: n.go(pose(bx, by, pick_z + 0.1))),
        ('down', lambda: n.line(pose(bx, by, pick_z))),
        ('suction on', lambda: (suction_2('attach'), n.carry((bx, by, bz), byaw, True))),
        ('lift', lambda: n.line(pose(bx, by, HIGH))),
        ('above table', lambda: n.go(pose(*TABLE, HIGH))),
        ('lower', lambda: n.line(pose(*TABLE, place_z))),
        ('suction off', lambda: (suction_2('detach'), n.carry(None, 0.0, False))),
        ('retreat', lambda: n.line(pose(*TABLE, HIGH))),
    ]
    for name, step in steps:
        print(name, flush=True)
        step()
    print('SHOEBOX UNLOADED')
    rclpy.shutdown()


def suction_2(command):
    subprocess.run(['gz', 'topic', '-t', f'/suction2/{command}',
                    '-m', 'gz.msgs.Empty', '-p', ' '], check=True)


if __name__ == '__main__':
    main()
