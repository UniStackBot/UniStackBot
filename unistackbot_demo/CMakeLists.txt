cmake_minimum_required(VERSION 3.16)
project(unistackbot_demo)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS
  scripts/demo_external_algorithm.py
  scripts/demo_host_client.py
  scripts/demo_joint_stream.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
