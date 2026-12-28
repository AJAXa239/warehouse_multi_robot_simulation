#!/usr/bin/env python3
import math
import re
import subprocess
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.parameter import Parameter
from control_msgs.action import FollowJointTrajectory
from geometry_msgs.msg import Pose, PoseStamped
from moveit_msgs.action import ExecuteTrajectory, MoveGroup
from moveit_msgs.msg import CollisionObject, Constraints, JointConstraint, PlanningScene
from moveit_msgs.srv import ApplyPlanningScene, GetCartesianPath, GetPositionIK
from shape_msgs.msg import SolidPrimitive
from trajectory_msgs.msg import JointTrajectoryPoint

ARM = (4.97, 14.30)                  # arm base, map frame
TABLE = (ARM[0] + 0.5, ARM[1])
TABLE_H, BOX_H, HANDLE = 0.4, 0.11, 0.04
TCP = 0.1034                         # panda_link8 to fingertip centre
DECK = 0.2575                        # tray floor above husky base
HIGH = 0.80


def pose(x, y, z):
    p = Pose()
    p.position.x, p.position.y, p.position.z = x, y, z
    p.orientation.x, p.orientation.y = 0.9239, -0.3827   # gripper pointing down
    p.orientation.w = 0.0
    return p


def spawn(name, x, y, z, size, static):
    s = f'<box><size>{size}</size></box>'
    mass = '' if static else (
        '<inertial><mass>0.05</mass><inertia><ixx>1.4e-5</ixx><iyy>1.4e-5</iyy>'
        '<izz>1.4e-5</izz></inertia></inertial>')
    sdf = (f'<sdf version="1.9"><model name="{name}"><static>{str(static).lower()}</static>'
           f'<link name="link">{mass}<collision name="c"><geometry>{s}</geometry>'
           '<surface><friction><ode><mu>1.5</mu><mu2>1.5</mu2></ode></friction></surface>'
           f'</collision><visual name="v"><geometry>{s}</geometry>'
           '<material><ambient>0.8 0.1 0.1 1</ambient><diffuse>0.8 0.1 0.1 1</diffuse>'
           '</material></visual></link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', name,
                    '-x', str(x), '-y', str(y), '-z', str(z)], check=True)


def spawn_shoebox(x, y, z):
    parts = ''
    for name, dz, size in (('body', 0.0, '0.30 0.18 0.11'), ('handle', 0.075, '0.04 0.04 0.04')):
        geo = f'<pose>0 0 {dz} 0 0 0</pose><geometry><box><size>{size}</size></box></geometry>'
        parts += (f'<collision name="{name}_c">{geo}<surface><friction><ode><mu>1.5</mu>'
                  '<mu2>1.5</mu2></ode></friction></surface></collision>'
                  f'<visual name="{name}_v">{geo}<material><ambient>0.6 0.4 0.2 1</ambient>'
                  '<diffuse>0.6 0.4 0.2 1</diffuse></material></visual>')
    sdf = ('<sdf version="1.9"><model name="cargo"><link name="link"><inertial><mass>0.2</mass>'
           '<inertia><ixx>7.4e-4</ixx><iyy>1.7e-3</iyy><izz>2.0e-3</izz></inertia></inertial>'
           f'{parts}</link></model></sdf>')
    subprocess.run(['ros2', 'run', 'ros_gz_sim', 'create', '-string', sdf, '-name', 'cargo',
                    '-x', str(x), '-y', str(y), '-z', str(z)], check=True)


def husky_pose():
    out = subprocess.run(['gz', 'model', '-m', 'husky', '-p'],
                         capture_output=True, text=True).stdout
    num = r'(-?[\d.]+(?:e-?\d+)?)'
    rows = re.findall(rf'\[{num} {num} {num}\]', out)
    if len(rows) < 2:
        raise SystemExit('Could not read the husky pose')
    xyz, rpy = rows[-2], rows[-1]
    return float(xyz[0]), float(xyz[1]), float(xyz[2]), float(rpy[2])


class Loader(Node):
    def __init__(self):
        super().__init__('load_cargo', parameter_overrides=[Parameter('use_sim_time', value=True)])
        self.move = ActionClient(self, MoveGroup, '/move_action')
        self.execute = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')
        self.hand = ActionClient(self, FollowJointTrajectory,
                                 '/panda_hand_controller/follow_joint_trajectory')
        self.ik = self.create_client(GetPositionIK, '/compute_ik')
        self.cart = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        self.scene = self.create_client(ApplyPlanningScene, '/apply_planning_scene')

    def wait(self, future):
        rclpy.spin_until_future_complete(self, future, timeout_sec=180)
        if not future.done():
            raise SystemExit('timed out')
        return future.result()

    def call(self, client, request):
        client.wait_for_service()
        return self.wait(client.call_async(request))

    def action(self, client, goal):
        client.wait_for_server()
        handle = self.wait(client.send_goal_async(goal))
        if not handle.accepted:
            raise SystemExit('goal rejected')
        return self.wait(handle.get_result_async()).result

    def add_box(self, name, x, y, z, size, yaw=0.0):
        obj = CollisionObject(id=name, operation=CollisionObject.ADD)
        obj.header.frame_id = 'world'
        obj.primitives = [SolidPrimitive(type=SolidPrimitive.BOX, dimensions=list(size))]
        p = Pose()
        p.position.x, p.position.y, p.position.z = x, y, z
        p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
        obj.primitive_poses = [p]
        scene = PlanningScene(is_diff=True)
        scene.world.collision_objects = [obj]
        self.call(self.scene, ApplyPlanningScene.Request(scene=scene))

    def go(self, target):
        req = GetPositionIK.Request()
        r = req.ik_request
        r.group_name, r.ik_link_name, r.avoid_collisions = 'panda_arm', 'panda_link8', True
        r.robot_state.is_diff = True
        r.pose_stamped = PoseStamped(pose=target)
        r.pose_stamped.header.frame_id = 'world'
        r.timeout.sec = 1
        for _ in range(10):
            res = self.call(self.ik, req)
            if res.error_code.val == 1:
                break
        else:
            raise SystemExit(f'no IK solution for {target.position}')
        js = res.solution.joint_state
        joints = [JointConstraint(joint_name=n, position=v, tolerance_above=0.001,
                                  tolerance_below=0.001, weight=1.0)
                  for n, v in zip(js.name, js.position)
                  if n.startswith('panda_joint')]
        goal = MoveGroup.Goal()
        q = goal.request
        q.group_name = 'panda_arm'
        q.goal_constraints = [Constraints(joint_constraints=joints)]
        q.num_planning_attempts, q.allowed_planning_time = 5, 5.0
        q.max_velocity_scaling_factor = q.max_acceleration_scaling_factor = 0.3
        q.start_state.is_diff = True
        goal.planning_options.planning_scene_diff.is_diff = True
        goal.planning_options.planning_scene_diff.robot_state.is_diff = True
        code = self.action(self.move, goal).error_code.val
        if code != 1:
            raise SystemExit(f'move failed, error {code}')

    def line(self, target):
        req = GetCartesianPath.Request(group_name='panda_arm', link_name='panda_link8',
                                       waypoints=[target], max_step=0.01,
                                       avoid_collisions=False)
        req.header.frame_id = 'world'
        req.start_state.is_diff = True
        if hasattr(req, 'max_velocity_scaling_factor'):
            req.max_velocity_scaling_factor = req.max_acceleration_scaling_factor = 0.2
        res = self.call(self.cart, req)
        if res.fraction < 0.95:
            raise SystemExit(f'straight path only {res.fraction:.0%}')
        self.action(self.execute, ExecuteTrajectory.Goal(trajectory=res.solution))

    def grip(self, width):
        goal = FollowJointTrajectory.Goal()
        goal.trajectory.joint_names = ['panda_finger_joint1', 'panda_finger_joint2']
        point = JointTrajectoryPoint(positions=[width, width])
        point.time_from_start.sec = 2
        goal.trajectory.points = [point]
        self.action(self.hand, goal)


def main():
    hx, hy, hz, yaw = husky_pose()
    floor = hz + DECK
    reach = math.hypot(hx - ARM[0], hy - ARM[1])
    print(f'tray at ({hx:.2f}, {hy:.2f}), reach {reach:.2f} m')
    if reach > 0.8:
        raise SystemExit('Husky is out of reach')

    spawn('load_table', *TABLE, TABLE_H / 2, f'0.36 0.24 {TABLE_H}', True)
    spawn_shoebox(*TABLE, TABLE_H + BOX_H / 2)

    rclpy.init()
    n = Loader()
    n.add_box('table', *TABLE, TABLE_H / 2, (0.36, 0.24, TABLE_H))
    n.add_box('husky', hx, hy, (floor - 0.01) / 2, (0.99, 0.58, floor - 0.01), yaw)

    pick_z = TABLE_H + BOX_H + HANDLE / 2 + TCP
    place_z = floor + 0.005 + BOX_H + HANDLE / 2 + TCP
    steps = [
        ('open', lambda: n.grip(0.04)),
        ('above box', lambda: n.go(pose(*TABLE, pick_z + 0.12))),
        ('down', lambda: n.line(pose(*TABLE, pick_z))),
        ('grasp', lambda: n.grip(0.015)),
        ('lift', lambda: n.line(pose(*TABLE, HIGH))),
        ('above tray', lambda: n.go(pose(hx, hy, HIGH))),
        ('lower', lambda: n.line(pose(hx, hy, place_z))),
        ('release', lambda: n.grip(0.04)),
        ('retreat', lambda: n.line(pose(hx, hy, HIGH))),
    ]
    for name, step in steps:
        print(name, flush=True)
        step()
    print('CARGO LOADED')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
