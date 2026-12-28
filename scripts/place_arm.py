#!/usr/bin/env python3
from pathlib import Path

ws = Path.home() / 'warehouse_ws/launch'


def replace(path, old, new):
    text = path.read_text()
    if old not in text:
        raise SystemExit(f'{path.name}: could not find {old!r}')
    path.write_text(text.replace(old, new, 1))


arm = ws / 'panda_gz.launch.py'
replace(arm, "PEDESTAL = 0.4\n",
        "PEDESTAL = 0.4\nBASE_X, BASE_Y = 4.97, 14.45   # load station arm, map frame\n")
replace(arm, "ET.SubElement(j, 'origin', xyz=f'0 0 {z}', rpy='0 0 0')",
        "xy = f'{BASE_X} {BASE_Y}' if parent == 'world' else '0 0'\n"
        "        ET.SubElement(j, 'origin', xyz=f'{xy} {z}', rpy='0 0 0')")
replace(arm, "'empty.sdf'", "'/tmp/warehouse.sdf'")
replace(arm, "'GZ_SIM_RESOURCE_PATH': '/opt/ros/jazzy/share',",
        "'GZ_SIM_RESOURCE_PATH': '/opt/ros/jazzy/share:'\n"
        "                       '/opt/ros/jazzy/share/nav2_minimal_tb4_sim/worlds',")

# the arm launch now provides /clock
nav = ws / 'husky_nav.launch.py'
replace(nav, "'/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',", "")
print('done')
