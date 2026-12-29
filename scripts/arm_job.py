#!/usr/bin/env python3
"""usage: arm_job.py <load|unload> <robot>"""
import sys
import rclpy
import fleet_run

job, ns = sys.argv[1], sys.argv[2]
rclpy.init()
if job == 'load':
    fleet_run.load(ns, f'cargo_{ns}')
else:
    fleet_run.unload(ns, f'cargo_{ns}', fleet_run.ROBOTS.index(ns))
rclpy.shutdown()
