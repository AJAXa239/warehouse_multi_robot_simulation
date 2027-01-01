# warehouse_multi_robot_simulation

3 Husky robots and 2 Franka Panda arms in a simulated warehouse (ROS 2 Jazzy,
Gazebo Harmonic, Nav2, MoveIt 2), running on a CPU-only laptop with 6 GB RAM.
One arm loads a box onto a robot, the robot drives across the warehouse, and
the second arm unloads it. The robots work overlapped and queue at the arms.

## Gazebo
The full delivery cycle in Gazebo Harmonic: a Panda arm places a box on a Husky, the robot drives across the warehouse, and a second arm unloads it. 
Three robots take turns at the arms, so the next one moves up while another is still delivering.

![image](docs/Multi2.gif)
![image](docs/Multi1.gif)

## Rviz
The same system in RViz: the warehouse map, the three Husky robots, their lidar scans and the Nav2 paths they plan. 
When two moving robots get too close, the C++ coordinator makes one wait for the other.

![image](docs/Multi_sim.gif)

## Setup
The scripts expect the repo at `~/warehouse_ws`.

    git clone https://github.com/AJAXa239/warehouse_multi_robot_simulation.git ~/warehouse_ws
    sudo apt install ros-jazzy-navigation2 ros-jazzy-nav2-bringup \
      ros-jazzy-nav2-minimal-tb4-sim ros-jazzy-ros-gz ros-jazzy-moveit \
      ros-jazzy-moveit-resources-panda-moveit-config ros-jazzy-gz-ros2-control \
      ros-jazzy-ros2-controllers ros-jazzy-rmw-cyclonedds-cpp ros-jazzy-xacro
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file://$HOME/warehouse_ws/cyclonedds.xml

## Run

    source /opt/ros/jazzy/setup.bash
    ~/warehouse_ws/scripts/start_fleet.sh
    cd ~/warehouse_ws/scripts && python3 fleet_run.py

For RViz only, start with `HEADLESS=1`, then
`ros2 launch ~/warehouse_ws/launch/rviz_fleet.launch.py`.

# Memory optimization: 3 robots and 2 arms on a 6 GB memory

## Problem
The overlapped 3-robot run used about 5.06 GB of 5.66 GB RAM and filled
the 2 GB swap. A robot's Nav2 stopped responding during the run.

## What I did
- **CycloneDDS** instead of the default Fast DDS.
- **Slimmer Nav2** per robot: map resolution 0.03 m to 0.09 m, costmaps at
  0.1 m, AMCL limited to 300-800 particles, and route, docking, waypoint
  follower and smoother servers removed.
- **Lighter Gazebo world:** shadows off, non-directional lights removed.
- **Less on screen:** no RViz, MoveIt and Nav2 in the background,
  browsers closed.
- **Tried ogre1** instead of ogre2, then reverted: colours looked wrong,
  and a robot hit a shelf while the lidar was rendered with ogre1.

## Result
A full run (3 deliveries, overlapped, 728 s) used about **2.85 GB**, down
from about 5 GB (roughly 43% less).

## Peak RAM during delivery runs
| Setup | Peak RAM |
|---|---|
| Fast DDS, full Nav2 | ~5.06 GB (2 GB swap full) |
| CycloneDDS, full Nav2 | ~5 GB |
| CycloneDDS, slim Nav2 | ~2.85 GB |



## Third-party assets
- Panda description: from the ROS package `moveit_resources_panda_description`
  (copy in `models/panda_description`; the code uses the installed package).
- Husky model: MARBLE_HUSKY_SENSOR_CONFIG_2 by OpenRobotics on Gazebo Fuel,
  modified (sensors removed, drive plugin and cargo tray added).
# warehouse_multi_robot_simulation
