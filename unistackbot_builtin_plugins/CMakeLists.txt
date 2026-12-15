cmake_minimum_required(VERSION 3.16)
project(unistackbot_builtin_plugins LANGUAGES CXX)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE RelWithDebInfo CACHE STRING "" FORCE)
endif()
find_package(unistackbot_contract REQUIRED)
find_package(unistackbot_common REQUIRED)
find_package(yaml-cpp REQUIRED)

add_library(position_solvers SHARED control_plugins/joint_position_plugins.cpp)
target_link_libraries(position_solvers PRIVATE unistackbot_common::ruckig
  unistackbot_contract::unistackbot_contract yaml-cpp)
install(TARGETS position_solvers EXPORT ${PROJECT_NAME}Targets LIBRARY DESTINATION lib/unistackbot_plugins)
install(DIRECTORY control_plugins DESTINATION include FILES_MATCHING PATTERN "*.hpp")

include(CTest)
if(BUILD_TESTING)
  foreach(adapter joint_position_adapter external_algorithm_adapter)
    add_executable(test_${adapter} control_plugins/test/test_${adapter}.cpp)
    target_include_directories(test_${adapter} PRIVATE control_plugins)
    target_compile_options(test_${adapter} PRIVATE -UNDEBUG)
    target_link_options(test_${adapter} PRIVATE -Wl,--wrap=_Znwm,--wrap=_Znam,--wrap=malloc)
    target_link_libraries(test_${adapter} PRIVATE unistackbot_contract::unistackbot_contract
      unistackbot_common::ruckig yaml-cpp)
  endforeach()
  add_test(NAME joint_position_adapter COMMAND test_joint_position_adapter)
  add_test(NAME external_algorithm_adapter COMMAND test_external_algorithm_adapter
    "${CMAKE_CURRENT_BINARY_DIR}/limits.yaml")
endif()

# A standard package config lets colcon expose this prefix to CMake consumers.
install(EXPORT ${PROJECT_NAME}Targets FILE ${PROJECT_NAME}Config.cmake
  NAMESPACE ${PROJECT_NAME}:: DESTINATION lib/cmake/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

install(DIRECTORY config DESTINATION share/${PROJECT_NAME})
