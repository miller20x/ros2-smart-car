cmake_minimum_required(VERSION 3.8)
project(imu_calib)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(accel_calib SHARED
  src/accel_calib/accel_calib.cpp
)
target_include_directories(accel_calib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(accel_calib
  Eigen3::Eigen
  yaml-cpp
)

add_executable(do_calib
  src/do_calib_node.cpp
  src/do_calib.cpp
)
target_include_directories(do_calib PRIVATE include)
ament_target_dependencies(do_calib rclcpp sensor_msgs)
target_link_libraries(do_calib accel_calib)

add_executable(apply_calib
  src/apply_calib_node.cpp
  src/apply_calib.cpp
)
target_include_directories(apply_calib PRIVATE include)
ament_target_dependencies(apply_calib rclcpp sensor_msgs)
target_link_libraries(apply_calib accel_calib)

install(TARGETS accel_calib
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS do_calib apply_calib
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

ament_export_include_directories(include)
ament_export_libraries(accel_calib)
ament_export_dependencies(Eigen3 yaml-cpp)

ament_package()
