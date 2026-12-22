cmake_minimum_required(VERSION 3.16)
project(external_algorithm_plugin LANGUAGES CXX)

add_library(servo_core INTERFACE)
target_include_directories(servo_core INTERFACE "${CMAKE_CURRENT_SOURCE_DIR}/core")
target_compile_features(servo_core INTERFACE cxx_std_17)
include(CTest)
if(BUILD_TESTING)
  add_executable(test_core test/test_core.cpp)
  target_link_libraries(test_core PRIVATE servo_core)
  target_compile_options(test_core PRIVATE -UNDEBUG)
  add_test(NAME servo_core COMMAND test_core)
endif()

option(CORE_ONLY "Build only the portable core and its test" OFF)
if(CORE_ONLY)
  return()
endif()
find_package(yaml-cpp REQUIRED)
find_package(unistackbot_contract 6 REQUIRED)

add_library(${PROJECT_NAME} SHARED adapter/plugin.cpp)
target_link_libraries(${PROJECT_NAME} PRIVATE servo_core yaml-cpp
  unistackbot_contract::unistackbot_contract)
install(TARGETS ${PROJECT_NAME} EXPORT ${PROJECT_NAME}Targets LIBRARY DESTINATION lib/unistackbot_plugins)
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

# A standard package config lets colcon expose this prefix to CMake consumers.
install(EXPORT ${PROJECT_NAME}Targets FILE ${PROJECT_NAME}Config.cmake
  NAMESPACE ${PROJECT_NAME}:: DESTINATION lib/cmake/${PROJECT_NAME})
install(FILES package.xml DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  add_executable(test_adapter test/test_adapter.cpp)
  target_compile_options(test_adapter PRIVATE -UNDEBUG)
  target_link_libraries(test_adapter PRIVATE ${PROJECT_NAME} unistackbot_contract::unistackbot_contract)
  add_test(NAME servo_adapter COMMAND test_adapter "${CMAKE_CURRENT_SOURCE_DIR}/config/default_params.yaml")
endif()
