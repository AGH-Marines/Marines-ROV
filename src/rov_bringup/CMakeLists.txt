cmake_minimum_required(VERSION 3.8)
project(rov_bringup)

find_package(ament_cmake REQUIRED)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
endif()

install(DIRECTORY
  launch
  rviz
  config
  urdf
  DESTINATION share/${PROJECT_NAME}/
)

install(PROGRAMS
  ../parameters_ui/ui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME pid_tuner_ui
)

ament_package()
