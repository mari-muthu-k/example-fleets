# Fleet assumptions

Outcome: **success**

## Counts

| Provenance | Values |
| --- | --- |
| provided | 12 |
| inferred | 9 |
| default | 28 |

## Inferred values

| Field | Value | Source |
| --- | --- | --- |
| `charging.robots.linen_bot.charger` | `linen_home` | `src/hospital_fleets/config/missions/linen_bot.yaml#stations/home` |
| `charging.robots.meal_bot.charger` | `meal_home` | `src/hospital_fleets/config/missions/meal_bot.yaml#stations/home` |
| `maps.levels[L1]` | `{"elevation": 0.0, "map_file": "src/hospital_fleets/maps/hospital.yaml", "name": "L1"}` | `src/hospital_fleets/maps/hospital.yaml` |
| `robots[linen_bot].namespace` | `/linen_bot` | `migration/fleet/fleet-interface.yaml#robots/linen_bot/namespace` |
| `robots[linen_bot].navigation_stack` | `ros1_move_base` | `migration/fleet/fleet-interface.yaml#robots/linen_bot` |
| `robots[meal_bot].namespace` | `/meal_bot` | `migration/fleet/fleet-interface.yaml#robots/meal_bot/namespace` |
| `robots[meal_bot].navigation_stack` | `ros1_move_base` | `migration/fleet/fleet-interface.yaml#robots/meal_bot` |
| `state_tracking.robots.linen_bot.odometry_topic` | `/linen_bot/odom` | `src/hospital_fleets/config/medical_bot_bridge.yaml#odom` |
| `state_tracking.robots.meal_bot.odometry_topic` | `/meal_bot/odom` | `src/hospital_fleets/config/medical_bot_bridge.yaml#odom` |

## Default values

| Field | Value | Basis |
| --- | --- | --- |
| `access.doors` | `[]` | No doors. (`no_doors`) |
| `access.emergency_stop` | `pause` | Emergency stop pauses the robot. (`estop_pause`) |
| `charging.recharge_soc` | `1.0` | Recharge at 20% battery and charge to 100%. (`recharge_threshold`) |
| `charging.recharge_threshold` | `0.2` | Recharge at 20% battery and charge to 100%. (`recharge_threshold`) |
| `fleet.account_for_battery_drain` | `true` | Fleet behaviour: park when idle, account for battery drain, publish fleet state at 10 Hz. (`fleet_settings`) |
| `fleet.ambient_system.power` | `20.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.battery_system.capacity` | `24.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.battery_system.charging_current` | `5.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.battery_system.voltage` | `12.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.finishing_request` | `park` | Fleet behaviour: park when idle, account for battery drain, publish fleet state at 10 Hz. (`fleet_settings`) |
| `fleet.footprint` | `0.3` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.mechanical_system.friction_coefficient` | `0.22` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.mechanical_system.mass` | `20.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.mechanical_system.moment_of_inertia` | `10.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.name` | `fleet` | Fleet name 'fleet' when no name is known. (`fleet_name`) |
| `fleet.publish_fleet_state` | `10.0` | Fleet behaviour: park when idle, account for battery drain, publish fleet state at 10 Hz. (`fleet_settings`) |
| `fleet.reversible` | `true` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.tool_system.power` | `0.0` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `fleet.vicinity` | `0.5` | Limits, footprint, battery, mechanical and power values of a small indoor robot; replace them with the robot's data sheet values. (`fleet_physics`) |
| `maps.robots.linen_bot.level` | `L1` | One map level, with an identity transform from the robot map frame. (`single_level`) |
| `maps.robots.linen_bot.transform` | `{"scale": 1.0, "tx": 0.0, "ty": 0.0, "yaw": 0.0}` | One map level, with an identity transform from the robot map frame. (`single_level`) |
| `maps.robots.meal_bot.level` | `L1` | One map level, with an identity transform from the robot map frame. (`single_level`) |
| `maps.robots.meal_bot.transform` | `{"scale": 1.0, "tx": 0.0, "ty": 0.0, "yaw": 0.0}` | One map level, with an identity transform from the robot map frame. (`single_level`) |
| `state_tracking.robots.linen_bot.battery_topic` | `null` | Robot state topics are chosen by message type from the robot's analyzed endpoints; no endpoint matched, so the topic is unset. (`state_from_analyzed_topics`) |
| `state_tracking.robots.linen_bot.mode_topic` | `null` | Robot state topics are chosen by message type from the robot's analyzed endpoints; no endpoint matched, so the topic is unset. (`state_from_analyzed_topics`) |
| `state_tracking.robots.meal_bot.battery_topic` | `null` | Robot state topics are chosen by message type from the robot's analyzed endpoints; no endpoint matched, so the topic is unset. (`state_from_analyzed_topics`) |
| `state_tracking.robots.meal_bot.mode_topic` | `null` | Robot state topics are chosen by message type from the robot's analyzed endpoints; no endpoint matched, so the topic is unset. (`state_from_analyzed_topics`) |
| `tasks.task_types` | `["patrol", "go-to-place"]` | Task types 'patrol' and 'go-to-place'. (`task_types`) |

## Unsupported rules

These rules are listed as `unsupported`. Doctor ROS did not generate, work around or approximate them; handle them manually during the rollout.

| Area | Rule | Reason | Provenance | Source |
| --- | --- | --- | --- | --- |
| traffic | Corridor capacity is 1 cart at a time (corridor_config.yaml corridor.capacity). | `unsupported`: `not_in_profile_schema_v1` | provided | `src/hospital_fleets/config/corridor_config.yaml` |

## Blocking problems

None.
