cmake_minimum_required(VERSION 3.8)
project(dxl_gripper)

find_package(ament_cmake REQUIRED)

install(DIRECTORY urdf config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/move_deg.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME move_deg
)

install(PROGRAMS scripts/dxl_monitor.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME dxl_monitor
)

install(PROGRAMS scripts/gripper_gui.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME gripper_gui
)

ament_package()
