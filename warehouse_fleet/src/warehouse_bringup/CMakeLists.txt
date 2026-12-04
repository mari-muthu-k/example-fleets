cmake_minimum_required(VERSION 3.0.2)
project(warehouse_bringup)
find_package(catkin REQUIRED)
catkin_package()
catkin_install_python(PROGRAMS
  scripts/mission_runner.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES
  warehouse.launch
  robot.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
