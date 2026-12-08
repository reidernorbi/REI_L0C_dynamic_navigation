cmake_minimum_required(VERSION 3.8)
project(rei_l0c_dynamic_navigation)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

set(ament_dependencies
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  nav2_msgs
  tf2
  tf2_ros
)

add_executable(dynamic_nav_node src/dynamic_nav_node.cpp)
ament_target_dependencies(dynamic_nav_node ${ament_dependencies})

add_executable(obstacle_mover_node src/obstacle_mover_node.cpp)
ament_target_dependencies(obstacle_mover_node ${ament_dependencies})

install(DIRECTORY
  launch
  worlds
  config
  models
  maps
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS
  dynamic_nav_node
  obstacle_mover_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
