cmake_minimum_required(VERSION 3.8)
project(velodyne_gazebo_plugins)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(gazebo_ros REQUIRED)
find_package(gazebo_dev REQUIRED)

link_directories(${GAZEBO_LIBRARY_DIRS} ${gazebo_dev_LIBRARY_DIRS})

add_library(gazebo_ros_velodyne_laser SHARED
  src/GazeboRosVelodyneLaser.cpp
)
target_include_directories(gazebo_ros_velodyne_laser PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${GAZEBO_INCLUDE_DIRS}
  ${gazebo_dev_INCLUDE_DIRS}
)
ament_target_dependencies(gazebo_ros_velodyne_laser
  rclcpp
  sensor_msgs
  gazebo_ros
  gazebo_dev
)
target_link_libraries(gazebo_ros_velodyne_laser ${GAZEBO_LIBRARIES} RayPlugin)

add_library(gazebo_ros_velodyne_gpu_laser SHARED
  src/GazeboRosVelodyneLaser.cpp
)
target_include_directories(gazebo_ros_velodyne_gpu_laser PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${GAZEBO_INCLUDE_DIRS}
  ${gazebo_dev_INCLUDE_DIRS}
)
ament_target_dependencies(gazebo_ros_velodyne_gpu_laser
  rclcpp
  sensor_msgs
  gazebo_ros
  gazebo_dev
)
target_link_libraries(gazebo_ros_velodyne_gpu_laser ${GAZEBO_LIBRARIES} GpuRayPlugin)
target_compile_definitions(gazebo_ros_velodyne_gpu_laser PRIVATE GAZEBO_GPU_RAY=1)

install(TARGETS
  gazebo_ros_velodyne_laser
  gazebo_ros_velodyne_gpu_laser
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(gazebo_ros_velodyne_laser gazebo_ros_velodyne_gpu_laser)
ament_export_dependencies(rclcpp sensor_msgs gazebo_ros gazebo_dev)
ament_package()
