cmake_minimum_required(VERSION 3.0.2)
project(warehouse_gazebo)
find_package(catkin REQUIRED)
catkin_package()
install(DIRECTORY worlds
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES
  warehouse_sim.launch
  spawn_robot.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
