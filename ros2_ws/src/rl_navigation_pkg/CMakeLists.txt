cmake_minimum_required(VERSION 3.8)
project(rl_navigation_pkg)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/rl_navigation_node.py
  scripts/train_td3.py
  scripts/test_td3.py
  scripts/start_training.sh
  scripts/start_testing.sh
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config launch worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
