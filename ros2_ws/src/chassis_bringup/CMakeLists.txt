cmake_minimum_required(VERSION 3.8)
project(chassis_bringup)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

add_executable(chassis_drive_node
  src/chassis_drive.cpp
  src/Quaternion_Solution.cpp
  src/posix_serial.cpp
)
target_include_directories(chassis_drive_node PRIVATE include)
ament_target_dependencies(chassis_drive_node
  rclcpp
  rcl_interfaces
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
)

ament_python_install_package(${PROJECT_NAME})

install(TARGETS chassis_drive_node
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/calibrate_linear.py
  scripts/calibrate_angular.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch config param rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
