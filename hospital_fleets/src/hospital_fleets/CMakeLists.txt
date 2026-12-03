cmake_minimum_required(VERSION 3.8)
project(hospital_fleets)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CorridorSummary.msg"
)
ament_export_dependencies(rosidl_default_runtime)
install(PROGRAMS scripts/mission_runner.py scripts/build_map.py scripts/fleet_monitor.py scripts/check_only_route.py scripts/check_stations.py scripts/start_gate.py scripts/corridor_watch.py DESTINATION lib/${PROJECT_NAME})
# Pure modules imported by the nodes above. Plain install(FILES): catkin_install_python
# would put exec wrappers with the same names in devel/lib, which shadow the real modules.
install(FILES
  scripts/corridor_config.py
  scripts/corridor_axis.py
  scripts/deadlock_tracker.py
  scripts/footprint_overlap.py
  DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config urdf worlds maps
  DESTINATION share/${PROJECT_NAME}
)
install(FILES
  hospital_sim.launch.xml
  robot.launch.xml
  move_base_hospital.launch.xml
  build_map.launch.xml
  hospital_fleets.launch.xml
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
