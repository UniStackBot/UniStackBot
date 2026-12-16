cmake_minimum_required(VERSION 3.16)
project(unistackbot_tool)

find_package(ament_cmake REQUIRED)

# 录制、黑匣子回读、实时体检与数据检查。
install(PROGRAMS
  scripts/record_verify.sh
  scripts/inspect_flight_mcap.py
  scripts/rt_machine_check.py
  scripts/check_effort_flips.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
