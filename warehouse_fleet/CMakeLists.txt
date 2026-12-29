cmake_minimum_required(VERSION 3.8)
project(warehouse_fleet)
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(gz_transport_vendor REQUIRED)
find_package(gz-transport13 REQUIRED)
find_package(gz_msgs_vendor REQUIRED)
find_package(gz-msgs10 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_executable(fleet_coordinator src/fleet_coordinator.cpp)
ament_target_dependencies(fleet_coordinator rclcpp rclcpp_action nav2_msgs)
target_link_libraries(fleet_coordinator
  gz-transport13::gz-transport13 gz-msgs10::gz-msgs10 yaml-cpp::yaml-cpp)

install(TARGETS fleet_coordinator DESTINATION lib/${PROJECT_NAME})
ament_package()
