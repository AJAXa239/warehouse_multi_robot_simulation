#!/usr/bin/env bash
for p in "ros2 launch" "gz sim" rviz2 component_container parameter_bridge \
         robot_state_publisher static_transform_publisher move_group; do
  pkill -f "$p"
done
echo stopped
