cmake_minimum_required(VERSION 3.8)
project(end_of_term)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic -O3)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(gazebo_dev REQUIRED)
find_package(gazebo_ros REQUIRED)

add_executable(end_of_term_navigation src/end_of_term_navigation.cpp)
ament_target_dependencies(end_of_term_navigation
  rclcpp
  rclcpp_action
  std_msgs
  geometry_msgs
  sensor_msgs
  nav2_msgs
  tf2
  tf2_geometry_msgs
)

add_executable(end_of_term_follower src/end_of_term_follower.cpp)
ament_target_dependencies(end_of_term_follower
  rclcpp
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

add_executable(end_of_term_patrol src/end_of_term_patrol.cpp)
ament_target_dependencies(end_of_term_patrol
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

add_executable(end_of_term_wall_follower src/end_of_term_wall_follower.cpp)
ament_target_dependencies(end_of_term_wall_follower
  rclcpp
  geometry_msgs
  sensor_msgs
)

add_executable(end_of_term_tf_monitor src/end_of_term_tf_monitor.cpp)
ament_target_dependencies(end_of_term_tf_monitor
  rclcpp
  geometry_msgs
  tf2
  tf2_ros
)

add_library(end_of_term_drone_plugin SHARED src/end_of_term_drone_plugin.cpp)
ament_target_dependencies(end_of_term_drone_plugin
  rclcpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf2_ros
  gazebo_dev
  gazebo_ros
)

install(TARGETS
  end_of_term_drone_plugin
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  end_of_term_navigation
  end_of_term_follower
  end_of_term_patrol
  end_of_term_wall_follower
  end_of_term_tf_monitor
  DESTINATION lib/${PROJECT_NAME}
)

ament_python_install_package(end_of_term_agent)

install(PROGRAMS
  scripts/end_of_term_web_server.py
  scripts/end_of_term_teleop.py
  scripts/end_of_term_drone_teleop.py
  scripts/end_of_term_agent_node.py
  scripts/end_of_term_agent_cli.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  behavior_trees
  launch
  worlds
  models
  map
  param
  rviz
  web
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
