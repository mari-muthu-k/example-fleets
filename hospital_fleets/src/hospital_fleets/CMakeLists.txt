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
  scripts/check_only_route.py
  scripts/check_stations.py
  scripts/start_gate.py
  scripts/corridor_watch.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
# Pure modules imported by the nodes above. Plain install(FILES): catkin_install_python
# would put exec wrappers with the same names in devel/lib, which shadow the real modules.
install(FILES
  scripts/corridor_config.py
  scripts/corridor_axis.py
  scripts/deadlock_tracker.py
  scripts/footprint_overlap.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY config urdf worlds maps
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
install(FILES
  hospital_sim.launch
  robot.launch
  move_base_hospital.launch
  build_map.launch
  hospital_fleets.launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
