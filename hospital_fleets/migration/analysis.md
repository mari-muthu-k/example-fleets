# Doctor ROS Analysis

Outcome: **success**

## Inventory

| Path | Category | Count | Items |
| --- | --- | --- | --- |
| `docker-compose.yaml` | `compose` | 1 |  |
| `src/hospital_fleets/CMakeLists.txt` | `source` | 1 |  |
| `src/hospital_fleets/build_map.launch` | `launch` | 1 |  |
| `src/hospital_fleets/build_map.launch` | `launch_argument` | 7 | `debug`, `gui`, `headless`, `paused`, `use_sim_time`, `verbose`, `world_name` |
| `src/hospital_fleets/build_map.launch` | `parameter` | 7 | `output`, `resolution`, `step`, `x_max`, `x_min`, `y_max`, `y_min` |
| `src/hospital_fleets/config/base_local_planner_params.yaml` | `parameter` | 1 |  |
| `src/hospital_fleets/config/corridor_config.yaml` | `parameter` | 1 |  |
| `src/hospital_fleets/config/costmap_common_params.yaml` | `parameter` | 1 |  |
| `src/hospital_fleets/config/global_costmap_params.yaml` | `parameter` | 1 |  |
| `src/hospital_fleets/config/local_costmap_params.yaml` | `parameter` | 1 |  |
| `src/hospital_fleets/config/missions/linen_bot.yaml` | `mission` | 1 |  |
| `src/hospital_fleets/config/missions/meal_bot.yaml` | `mission` | 1 |  |
| `src/hospital_fleets/hospital_fleets.launch` | `launch` | 1 |  |
| `src/hospital_fleets/hospital_fleets.launch` | `launch_argument` | 2 | `deadlock_timeout`, `timeout` |
| `src/hospital_fleets/hospital_fleets.launch` | `parameter` | 8 | `/use_sim_time`, `collision_margin`, `config`, `deadlock_timeout`, `timeout` |
| `src/hospital_fleets/hospital_sim.launch` | `launch` | 1 |  |
| `src/hospital_fleets/hospital_sim.launch` | `launch_argument` | 8 | `debug`, `gui`, `headless`, `paused`, `use_sim_time`, `verbose`, `world_name` |
| `src/hospital_fleets/hospital_sim.launch` | `parameter` | 1 | `frame_id` |
| `src/hospital_fleets/maps/hospital.pgm` | `map` | 1 |  |
| `src/hospital_fleets/maps/hospital.yaml` | `map` | 1 |  |
| `src/hospital_fleets/move_base_hospital.launch` | `launch` | 1 |  |
| `src/hospital_fleets/move_base_hospital.launch` | `launch_argument` | 8 | `footprint`, `initial_x`, `initial_y`, `initial_yaw`, `length`, `localization`, `robot_name`, `width` |
| `src/hospital_fleets/move_base_hospital.launch` | `parameter` | 25 | `base_frame_id`, `base_local_planner`, `global_costmap/footprint`, `global_costmap/robot_base_frame`, `global_frame_id`, `initial_pose_a`, `initial_pose_x`, `initial_pose_y`, +12 more |
| `src/hospital_fleets/move_base_hospital.launch` | `remap` | 2 | `map -> /map`, `static_map -> /static_map` |
| `src/hospital_fleets/msg/CorridorSummary.msg` | `source` | 1 |  |
| `src/hospital_fleets/package.xml` | `source` | 1 |  |
| `src/hospital_fleets/robot.launch` | `launch` | 1 |  |
| `src/hospital_fleets/robot.launch` | `launch_argument` | 18 | `cargo`, `color`, `initial_x`, `initial_y`, `initial_yaw`, `length`, `localization`, `mission`, +7 more |
| `src/hospital_fleets/robot.launch` | `parameter` | 4 | `/use_sim_time`, `mission_file`, `robot_description`, `use_start_gate` |
| `src/hospital_fleets/scripts/build_map.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/check_only_route.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/check_stations.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/corridor_axis.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/corridor_config.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/corridor_watch.py` | `qos` | 3 | `latch`, `queue_size` |
| `src/hospital_fleets/scripts/corridor_watch.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/corridor_watch.py` | `topic` | 2 | `/corridor_watch/summary`, `/gazebo/model_states` |
| `src/hospital_fleets/scripts/corridor_watch.py` | `topic_template` | 2 | `/{c}/move_base/goal`, `/{c}/move_base/status` |
| `src/hospital_fleets/scripts/deadlock_tracker.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/fleet_monitor.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/fleet_monitor.py` | `topic_template` | 1 | `{topic}` |
| `src/hospital_fleets/scripts/footprint_overlap.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/mission_runner.py` | `action` | 1 | `move_base` |
| `src/hospital_fleets/scripts/mission_runner.py` | `qos` | 5 | `latch`, `queue_size` |
| `src/hospital_fleets/scripts/mission_runner.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/mission_runner.py` | `topic` | 3 | `cmd_vel`, `mission/ready`, `mission/status` |
| `src/hospital_fleets/scripts/start_gate.py` | `qos` | 2 | `latch`, `queue_size` |
| `src/hospital_fleets/scripts/start_gate.py` | `source` | 1 |  |
| `src/hospital_fleets/scripts/start_gate.py` | `topic` | 1 | `/start_gate/go` |
| `src/hospital_fleets/scripts/start_gate.py` | `topic_template` | 2 | `/{c}/amcl_pose`, `/{c}/mission/ready` |

## Fleet Interface

Topology: `shared_ros_master`

### Robot `linen_bot`
Namespace: `/linen_bot`
Frames: map, world
- action: `move_base` (MoveBaseAction)
- topic: `cmd_vel` (Twist)
- topic: `mission/ready` (Bool)
- topic: `mission/status` (String)
### Robot `meal_bot`
Namespace: `/meal_bot`
Frames: map, world
- action: `move_base` (MoveBaseAction)
- topic: `cmd_vel` (Twist)
- topic: `mission/ready` (Bool)
- topic: `mission/status` (String)

### Fleet scope
- topic: `/corridor_watch/summary`
- topic: `/gazebo/model_states`
- topic: `/start_gate/go`

## Fleet configuration files

No fleet configuration files were found.

## Jazzy dependencies

Snapshot date: 2026-11-30

Counts: on jazzy: 6, renamed: 13, workspace: 0, vendored: 1, system key: 2, not on jazzy: 0

| Package | Dependency | Class | ROS 2 target | Robots |
| --- | --- | --- | --- | --- |
| hospital_fleets | actionlib | renamed |  | linen_bot, meal_bot |
| hospital_fleets | amcl | renamed | nav2_amcl | linen_bot, meal_bot |
| hospital_fleets | aws_robomaker_hospital_world | vendored |  | linen_bot, meal_bot |
| hospital_fleets | catkin | renamed |  | linen_bot, meal_bot |
| hospital_fleets | dwa_local_planner | renamed | dwb_core | linen_bot, meal_bot |
| hospital_fleets | gazebo_msgs | renamed | ros_gz_interfaces | linen_bot, meal_bot |
| hospital_fleets | gazebo_plugins | renamed | ros_gz_bridge | linen_bot, meal_bot |
| hospital_fleets | gazebo_ros | renamed | ros_gz_sim | linen_bot, meal_bot |
| hospital_fleets | geometry_msgs | on jazzy |  | linen_bot, meal_bot |
| hospital_fleets | map_server | renamed | nav2_map_server | linen_bot, meal_bot |
| hospital_fleets | message_generation | renamed |  | linen_bot, meal_bot |
| hospital_fleets | message_runtime | renamed |  | linen_bot, meal_bot |
| hospital_fleets | move_base | renamed | nav2_bringup | linen_bot, meal_bot |
| hospital_fleets | move_base_msgs | renamed | nav2_msgs | linen_bot, meal_bot |
| hospital_fleets | python3-numpy | system key |  | linen_bot, meal_bot |
| hospital_fleets | python3-yaml | system key |  | linen_bot, meal_bot |
| hospital_fleets | robot_state_publisher | on jazzy |  | linen_bot, meal_bot |
| hospital_fleets | rospy | renamed | rclpy | linen_bot, meal_bot |
| hospital_fleets | std_msgs | on jazzy |  | linen_bot, meal_bot |
| hospital_fleets | std_srvs | on jazzy |  | linen_bot, meal_bot |
| hospital_fleets | tf2_ros | on jazzy |  | linen_bot, meal_bot |
| hospital_fleets | xacro | on jazzy |  | linen_bot, meal_bot |

## Topic templates

- `/{c}/amcl_pose` (variables: c)
- `/{c}/mission/ready` (variables: c)
- `/{c}/move_base/goal` (variables: c)
- `/{c}/move_base/status` (variables: c)
- `{topic}` (variables: topic)

## Unresolved

