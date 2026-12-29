# warehouse_multi_robot_simulation

3 Husky robots and 2 Franka Panda arms in a simulated warehouse (ROS 2 Jazzy,
Gazebo Harmonic, Nav2, MoveIt 2), running on a CPU-only laptop with 6 GB RAM.
One arm loads a box onto a robot, the robot drives across the warehouse, and
the second arm unloads it. The robots work overlapped and queue at the arms.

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

## Memory optimization
See [docs/memory_optimization.md](docs/memory_optimization.md).

## Simulated parts and limitations
- Docking teleports the robot to the station.
- Suction is a Gazebo detachable joint.
- The arms read true positions from Gazebo.
- The queue order is fixed; there is no task allocator.

## Third-party assets
- Panda description: from the ROS package `moveit_resources_panda_description`
  (copy in `models/panda_description`; the code uses the installed package).
- Husky model: MARBLE_HUSKY_SENSOR_CONFIG_2 by OpenRobotics on Gazebo Fuel,
  modified (sensors removed, drive plugin and cargo tray added).
# warehouse_multi_robot_simulation
