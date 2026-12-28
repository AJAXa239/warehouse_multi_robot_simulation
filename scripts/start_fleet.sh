#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
cd ~/warehouse_ws
W=$(ros2 pkg prefix nav2_minimal_tb4_sim)/share/nav2_minimal_tb4_sim/worlds
xacro $W/warehouse.sdf headless:=false -o /tmp/warehouse.sdf
python3 scripts/lighten_world.py

echo "1/4 warehouse, arm 1, MoveIt"
nohup ros2 launch launch/panda_gz.launch.py > /tmp/arm1.log 2>&1 &
sleep 45
echo "2/4 three Huskies"
python3 scripts/spawn_fleet.py > /tmp/spawn.log 2>&1 || { cat /tmp/spawn.log; exit 1; }
echo "3/4 arm 2"
nohup ros2 launch launch/panda2.launch.py > /tmp/arm2.log 2>&1 &
sleep 30
echo "4/4 Nav2 for 3 robots"
nohup ros2 launch launch/fleet_nav.launch.py > /tmp/nav.log 2>&1 &
sleep 100

for r in husky1 husky2 husky3; do
  echo -n "$r: "; ros2 lifecycle get /$r/bt_navigator
done
gz topic -e -t /stats -n 1 | grep real_time_factor
free -h
