cmake_minimum_required(VERSION 3.0.2)
project(hospital_fleets)
find_package(catkin REQUIRED COMPONENTS message_generation)
add_message_files(FILES CorridorSummary.msg)
generate_messages()
catkin_package(CATKIN_DEPENDS message_runtime)
catkin_install_python(PROGRAMS
  scripts/mission_runner.py
  scripts/build_map.py
  scripts/fleet_monitor.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config urdf
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES
  robot.launch
  move_base_hospital.launch
  build_map.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
