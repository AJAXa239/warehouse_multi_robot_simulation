#!/usr/bin/env python3
import math
import sys
import rclpy
from geometry_msgs.msg import PoseStamped
from nav2_simple_commander.robot_navigator import BasicNavigator, TaskResult

# name: list of (x, y, yaw) goals in the map frame, the last one is the station
ROUTES = {
    'load': [(3.17, 13.65, 0.0), (4.97, 13.65, 0.0)],
    'unload': [(12.29, -17.85, 0.0)],
}


def make_pose(x, y, yaw):
    goal = PoseStamped()
    goal.header.frame_id = 'map'
    goal.pose.position.x = x
    goal.pose.position.y = y
    goal.pose.orientation.z = math.sin(yaw / 2)
    goal.pose.orientation.w = math.cos(yaw / 2)
    return goal


def main():
    if len(sys.argv) != 2 or sys.argv[1] not in ROUTES:
        raise SystemExit(f'usage: go_to_station.py {list(ROUTES)}')

    rclpy.init()
    nav = BasicNavigator()
    name = sys.argv[1]

    for x, y, yaw in ROUTES[name]:
        nav.goToPose(make_pose(x, y, yaw))
        while not nav.isTaskComplete():
            pass
        if nav.getResult() != TaskResult.SUCCEEDED:
            print(f'{name}: FAILED on the way to ({x}, {y})')
            sys.exit(1)

    print(f'{name}: REACHED')
    rclpy.shutdown()


if __name__ == '__main__':
    main()
