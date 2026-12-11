cmake_minimum_required(VERSION 3.8)
project(waypoint_mission_sender)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)

add_executable(waypoint_mission_sender src/waypoint_mission_sender.cpp)
target_include_directories(waypoint_mission_sender PRIVATE include)
ament_target_dependencies(
  waypoint_mission_sender
  rclcpp
  rclcpp_action
  geometry_msgs
  nav_msgs
  nav2_msgs
)

install(TARGETS waypoint_mission_sender DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
