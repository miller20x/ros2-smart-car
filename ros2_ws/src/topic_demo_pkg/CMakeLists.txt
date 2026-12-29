cmake_minimum_required(VERSION 3.8)
project(topic_demo_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Gps.msg"
)

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")

add_executable(talker src/talker.cpp)
ament_target_dependencies(talker rclcpp std_msgs)

add_executable(listener src/listener.cpp)
ament_target_dependencies(listener rclcpp std_msgs)

add_executable(gps_talker src/gps_talker.cpp)
ament_target_dependencies(gps_talker rclcpp std_msgs)
target_link_libraries(gps_talker "${cpp_typesupport_target}")

add_executable(gps_listener src/gps_listener.cpp)
ament_target_dependencies(gps_listener rclcpp std_msgs)
target_link_libraries(gps_listener "${cpp_typesupport_target}")

install(TARGETS talker listener gps_talker gps_listener
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/talker.py
  scripts/listener.py
  scripts/gps_talker.py
  scripts/gps_listener.py
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
