cmake_minimum_required(VERSION 3.0.2)
project(warehouse_navigation)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY config maps
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES
  move_base_warehouse.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
