# Verification

- Overall verdict: **FAIL** (decided by linen_bot, meal_bot)
- Migration branch: `ros2-jazzy-1.2.5`
- Baseline commit: `d138e1eb7f22e8fba3bfc3c3d24b32662ad143b7`
- Build log: `migration/logs/build.json` (success)

Verdict precedence: FAIL > UNRESOLVED > PARTIAL > PASS. UNRESOLVED means a check could not be evaluated; it is never shown as PASS.

| Robot | Overall | Replay | Graph | QoS | Scenario | Deciding checks | Attempt | Repair allowed |
| --- | --- | --- | --- | --- | --- | --- | --- | --- |
| linen_bot | FAIL | UNRESOLVED | FAIL | UNRESOLVED | FAIL | graph, scenario | 0 | yes |
| meal_bot | FAIL | UNRESOLVED | PASS | UNRESOLVED | FAIL | scenario | 0 | yes |

## Failures

| Robot | Check | Criterion | Severity | Expected | Observed | Evidence |
| --- | --- | --- | --- | --- | --- | --- |
| linen_bot | replay | dependency:baseline | unresolved | baseline available | no baseline bag (source none); add inputs.yaml or import a ROS 1 bag | `migration/baseline/linen_bot/baseline.yaml` |
| linen_bot | graph | node:/linen_bot/robot_state_publisher | hard | ROS 2 node /linen_bot/robot_state_publisher (from ROS 1 /linen_bot/robot_state_publisher) | not running | `migration/verification/linen_bot/graph.json` |
| linen_bot | graph | node:/map_server | hard | ROS 2 node /map_server (from ROS 1 /map_server) | not running | `migration/verification/linen_bot/graph.json` |
| linen_bot | qos | history:publisher:/linen_bot/collision_monitor@/linen_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/linen_bot/qos.json` |
| linen_bot | qos | history:publisher:/linen_bot/docking_server@/linen_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/linen_bot/qos.json` |
| linen_bot | qos | history:publisher:/linen_bot/mission_runner@/linen_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/linen_bot/qos.json` |
| linen_bot | qos | history:publisher:/linen_bot/mission_runner@/linen_bot/mission/ready | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/linen_bot/qos.json` |
| linen_bot | qos | history:publisher:/linen_bot/mission_runner@/linen_bot/mission/status | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/linen_bot/qos.json` |
| linen_bot | scenario | reached:corridor_west | hard | reached | not reached | `migration/verification/linen_bot/scenario.json` |
| linen_bot | scenario | reached:corridor_east | hard | reached | not reached | `migration/verification/linen_bot/scenario.json` |
| linen_bot | scenario | reached_count | hard | 2 goals reached | 0 goals reached | `migration/verification/linen_bot/scenario.json` |
| linen_bot | scenario | order | hard | corridor_west -> corridor_east | no goals | `migration/verification/linen_bot/scenario.json` |
| meal_bot | replay | dependency:baseline | unresolved | baseline available | no baseline bag (source none); add inputs.yaml or import a ROS 1 bag | `migration/baseline/meal_bot/baseline.yaml` |
| meal_bot | qos | history:publisher:/meal_bot/collision_monitor@/meal_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/meal_bot/qos.json` |
| meal_bot | qos | history:publisher:/meal_bot/docking_server@/meal_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/meal_bot/qos.json` |
| meal_bot | qos | history:publisher:/meal_bot/mission_runner@/meal_bot/cmd_vel | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/meal_bot/qos.json` |
| meal_bot | qos | history:publisher:/meal_bot/mission_runner@/meal_bot/mission/ready | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/meal_bot/qos.json` |
| meal_bot | qos | history:publisher:/meal_bot/mission_runner@/meal_bot/mission/status | unresolved | history KEEP_LAST depth 1 | history unknown | `migration/verification/meal_bot/qos.json` |
| meal_bot | scenario | reached:corridor_east | hard | reached | not reached | `migration/verification/meal_bot/scenario.json` |
| meal_bot | scenario | reached:corridor_west | hard | reached | not reached | `migration/verification/meal_bot/scenario.json` |
| meal_bot | scenario | reached_count | hard | 2 goals reached | 0 goals reached | `migration/verification/meal_bot/scenario.json` |
| meal_bot | scenario | order | hard | corridor_east -> corridor_west | no goals | `migration/verification/meal_bot/scenario.json` |
