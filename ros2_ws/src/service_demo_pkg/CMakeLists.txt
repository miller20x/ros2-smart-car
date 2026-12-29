cmake_minimum_required(VERSION 3.8)
project(service_demo_pkg)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(rclcpp REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "srv/DetectChar.srv"
)

rosidl_get_typesupport_target(cpp_typesupport_target "${PROJECT_NAME}" "rosidl_typesupport_cpp")

add_executable(detect_server src/detect_server.cpp)
ament_target_dependencies(detect_server rclcpp)
target_link_libraries(detect_server "${cpp_typesupport_target}")

add_executable(detect_client src/detect_client.cpp)
ament_target_dependencies(detect_client rclcpp)
target_link_libraries(detect_client "${cpp_typesupport_target}")

install(TARGETS detect_server detect_client
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/detect_server.py
  scripts/detect_client.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
