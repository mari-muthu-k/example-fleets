# Implementation Plan: hospital-fleets

## Overview

Build `hospital_fleets/` next to `my_hospital_fleet/` (never edited), in the order scaffold, world and map, corridor config, missions, watch node, optional property tests, README, acceptance run, PR. Everything is committed on branch `hospital-fleets` with short lowercase one-line messages and no trailers. Nothing coordinates the carts and nothing forces failures. Only mission timing, spawn poses and geometry may be tuned. Only task 6 (property tests) is optional.

## Tasks

- [x] 1. Scaffold the fleet from my_hospital_fleet
  - [x] 1.1 Create `hospital_fleets/` files and catkin package
    - Create the branch `hospital-fleets` if it does not exist.
    - Copy and rename: `Dockerfile` (image `hospital_fleets:noetic`), `docker-compose.yaml` (project name `hospital_fleets`, every `container_name` prefixed `hospital_fleets_`, no `ports`), `.env` and `.env.example` (with `GUI`).
    - Create `src/hospital_fleets/` with `package.xml` and `CMakeLists.txt` (package `hospital_fleets`, message generation for `msg/CorridorSummary.msg` with `int32 trips`, `int32 deadlocks`, `int32 collisions`, `int32 aborted_goals`, `float32 stuck_time`).
    - Copy `robot.launch`, `move_base_hospital.launch`, `config/*.yaml` (amcl and move_base params, unchanged), `urdf/`, `scripts/build_map.py`, `build_map.launch`, `fleet_monitor.py` and `scripts/mission_runner.py` from `my_hospital_fleet/`. Drop cargo/items (`hospital_logistics.py`, `items.yaml`, the `items_file` param).
    - Do not add any file under `my_hospital_fleet/`.
    - _Requirements: 1.1, 1.2, 1.3, 4.1, 4.2, 4.6_

  - [x] 1.2 Add the root README fleets table row and commit
    - Add exactly one row `hospital_fleets` linking to `hospital_fleets/` in the root `README.md` fleets table.
    - Commit with a short lowercase message.
    - _Requirements: 1.4, 1.5, 10.1_

- [x] 2. Corridor world and map
  - [x] 2.1 Create the world file and sim launch
    - Create `worlds/hospital_fleets.world` that includes the AWS hospital world and adds `corridor_liner_north`, `corridor_liner_south` and the five `renovation_barrier_*` models, using the exact centres and sizes in the design.
    - Create `hospital_sim.launch` passing `world_name` to that world file.
    - _Requirements: 2.1, 2.2, 2.4_

  - [x] 2.2 Rebuild the map, add `check_only_route.py`, run it and commit
    - Run `build_map` in docker against the new world. Commit the new `maps/hospital.pgm` and `maps/hospital.yaml`.
    - Write `scripts/check_only_route.py` (flood fill at 0.3 m and 0.1 m inflation: west and east disconnected with the corridor plugged, connected when open). Run it. It must exit 0.
    - Commit.
    - _Requirements: 2.2, 2.3, 2.5_

- [x] 3. Corridor config and station check
  - [x] 3.1 Write `corridor_config.yaml` and `corridor_config.py`
    - Add `config/corridor_config.yaml` with the values in the design.
    - Add `corridor_config.py` with `CorridorConfig.load(path)` and `ConfigError(field, reason)`. It validates all four corridor fields and both station poses, with no defaults.
    - _Requirements: 3.1, 3.4_

  - [x] 3.2 Write `check_stations.py`
    - Pure matcher: distance <= 0.01 m and wrapped yaw difference <= 0.01 rad.
    - Compare `corridor_west` and `corridor_east` in each mission file against the config. On mismatch, print which station and mission differ and exit non-zero.
    - _Requirements: 3.2, 3.5_

- [x] 4. Missions, start gate and cart services
  - [x] 4.1 Mission files, `start_gate.py` and the mission_runner hook
    - Create `config/missions/linen_bot.yaml`, `meal_bot.yaml` and `waste_bot.yaml`. Each has stations including `corridor_west` and `corridor_east`, a looping route and a `start_delay`. linen_bot goes west to east, meal_bot east to west, and waste_bot west to east after a short delay. Explain timing in comments.
    - Add `start_gate.py`: wait for every cart's `amcl_pose` and mission_runner `ready`, then publish latched `/start_gate/go`. After 120 s of sim time without full readiness, log one error per not-ready cart and do not release.
    - Add the small `use_start_gate` param hook to `mission_runner.py`: publish `ready`, then wait for `/start_gate/go` before the first goal. Behaviour is unchanged when the param is false.
    - Create the top-level `hospital_fleets.launch` that runs `check_stations.py` with `required="true"`.
    - _Requirements: 3.2, 3.5, 4.3, 4.4, 5.1, 5.2, 5.3, 5.6_

  - [x] 4.2 Compose services for the three carts and spawn points
    - Add `linen-bot`, `meal-bot` and `waste-bot` services (namespaced, `robot.launch`, `restart: on-failure` per container) plus `ros-master` and `gazebo-hospital-sim`. Container names are prefixed `hospital_fleets_` and there are no ports.
    - Set spawn poses from the design (linen_bot about (-5.0, -17.5), waste_bot about (-5.0, -20.5), meal_bot about (5.0, -9.0)). Check each is free on the new map.
    - Set initial `start_delay` values so linen_bot and meal_bot meet head-on within 60 s and waste_bot queues within 3 m of linen_bot's rear. Final tuning happens in task 8.
    - Commit.
    - _Requirements: 1.1, 1.2, 1.6, 4.1, 4.5, 5.3, 5.4, 5.5_

- [x] 5. Corridor watch
  - [x] 5.1 Pure modules: `corridor_axis.py`, `deadlock_tracker.py`, `footprint_overlap.py`
    - `corridor_axis.py`: along-axis `progress(pose)` increasing toward `corridor_east`, and `inside_corridor(pose)`.
    - `deadlock_tracker.py`: per-cart progress toward the goal direction. Progress counts only when the along-axis value improves by more than `progress_epsilon` (0.05 m). Back-off and in-place rotation never reset the timer. A cart is stuck once `sim_t - last_improved_t >= deadlock_timeout`. A Deadlock is open while 2 or more carts inside the corridor are stuck.
    - `footprint_overlap.py`: oriented-rectangle (SAT) overlap.
    - _Requirements: 6.1, 6.2, 6.5_

  - [x] 5.2 `corridor_watch.py`, summary topic and compose service
    - Load `CorridorConfig` at startup. On `ConfigError`, log the field and shut down with no defaults.
    - Read `deadlock_timeout` (default 30 plus one warning if missing, non-numeric or <= 0).
    - Log one line per incident: `<sim_t> DEADLOCK <carts>`, `<sim_t> COLLISION <a> <b>`, `<sim_t> ABORTED <cart>`. Use `unavailable` for the time if sim time is missing. No repeat lines while an incident continues.
    - Count Trips. Accumulate `stuck_time`. Publish `/corridor_watch/summary` every 1 s and log every 10 s of sim time. Print a final summary on shutdown. Start at all zeros. Pause periodic output with one message if sim time is unavailable.
    - Add the `corridor-watch` compose service (runs `start_gate.py` and `corridor_watch.py`). Commit.
    - _Requirements: 3.3, 3.4, 6.1, 6.2, 6.3, 6.4, 6.5, 6.6, 6.7, 6.8, 7.1, 7.2, 7.3, 7.4, 7.5_

- [ ] 6. Property tests (optional, pure Python, pytest + Hypothesis, one small test file per property)
  - [ ]* 6.1 Property test for back-off and rotation never counting as progress
    - **Property 1: Back-off and rotation never count as progress**
    - **Validates: Requirements 6.1**

  - [ ]* 6.2 Property test for the deadlock timer
    - **Property 2: Deadlock timer fires exactly at the configured timeout**
    - **Validates: Requirements 6.1, 6.5**

  - [ ]* 6.3 Property test for footprint overlap
    - **Property 3: Footprint overlap is symmetric and matches direct rectangle intersection**
    - **Validates: Requirements 6.2**

  - [ ]* 6.4 Property test for Corridor_Config validation
    - **Property 4: Corridor_Config validation accepts iff every field is present and in range**
    - **Validates: Requirements 3.1, 3.4**

  - [ ]* 6.5 Property test for station matching
    - **Property 5: Station match is a pure distance/angle comparison**
    - **Validates: Requirements 3.2, 3.5**

- [x] 7. README
  - [x] 7.1 Write `hospital_fleets/README.md` (at most 150 lines)
    - Sections: what the demo shows (max 5 sentences), before and after (max 3 sentences each), prerequisites, two command blocks (GUI and `GUI=false`), a numbered list of at most 6 camera steps ending with the corridor being visible, and a field-by-field explanation of the summary. Leave a marked placeholder for the real corridor_watch output.
    - _Requirements: 8.1, 8.2, 8.3, 8.5_

- [x] 8. Checkpoint - build and acceptance runs
  - [x] 8.1 Docker build
    - Run `docker compose build` in `hospital_fleets/`. Fix any errors.
    - With `GUI=false` and no `DISPLAY`, confirm Gazebo, the ROS master and the three carts are running within 300 s.
    - _Requirements: 1.6_

  - [x] 8.2 Acceptance run 1 and run 2
    - Run 1: `docker compose up` with `GUI=false` from fresh state, then `docker compose down`. Run 2: the same again from fresh state.
    - Each run must log at least one `DEADLOCK` within about 3 min (180 s of sim time). If not, adjust only mission timing, spawn poses or geometry (re-run `build_map` and `check_only_route.py` after any geometry change), commit and repeat both runs.
    - Save the complete, unedited corridor_watch output of each run, labelled Run 1 and Run 2.
    - _Requirements: 9.1, 9.2, 9.3, 9.4_

  - [x] 8.3 Verify the robots really behave as intended
    - From the run logs, confirm that linen_bot and meal_bot meet head-on inside the corridor within 60 s of the gate release, with meeting time within 5 s between runs.
    - Confirm waste_bot queues within 3 m behind a meeting cart within 60 s.
    - Confirm the incidents come from the normal move_base stack, with no velocity, goal or pose published on a cart's behalf and no coordination between carts.
    - _Requirements: 4.3, 4.4, 5.3, 5.4, 5.5_

  - [x] 8.4 Fill the README example and commit
    - Paste a real corridor_watch output excerpt from the acceptance run into the README. Check it is still at most 150 lines and that each field in the example is explained.
    - Commit.
    - _Requirements: 8.4, 8.5_

- [x] 9. Final delivery
  - [x] 9.1 Verify, push and open the PR
    - Confirm `git diff` and `git status` for `my_hospital_fleet/` are empty.
    - Check all commit messages on the branch are one line, lowercase, 72 characters or fewer, with no trailers.
    - Push `hospital-fleets` and open exactly one PR with `gh pr create` against the default branch. Do not merge. If the push or PR fails, report it and leave the local commits unchanged (no force-push).
    - Report both corridor_watch outputs in the final report.
    - _Requirements: 1.5, 9.4, 10.1, 10.2, 10.3, 10.4_

## Notes

- Only task 6 and its sub-tasks (marked `*`) are optional. There are no per-edge-case tests, matching the design's Testing Strategy.
- The acceptance run (task 8) is the end-to-end proof for the world, navigation and timing requirements.
- Never edit anything under `my_hospital_fleet/`.

## Task Dependency Graph

```json
{
  "waves": [
    { "id": 0, "tasks": ["1.1"] },
    { "id": 1, "tasks": ["1.2"] },
    { "id": 2, "tasks": ["2.1"] },
    { "id": 3, "tasks": ["2.2"] },
    { "id": 4, "tasks": ["3.1"] },
    { "id": 5, "tasks": ["3.2"] },
    { "id": 6, "tasks": ["4.1"] },
    { "id": 7, "tasks": ["4.2"] },
    { "id": 8, "tasks": ["5.1"] },
    { "id": 9, "tasks": ["5.2"] },
    { "id": 10, "tasks": ["6.1", "6.2", "6.3", "6.4", "6.5"] },
    { "id": 11, "tasks": ["7.1"] },
    { "id": 12, "tasks": ["8.1"] },
    { "id": 13, "tasks": ["8.2"] },
    { "id": 14, "tasks": ["8.3"] },
    { "id": 15, "tasks": ["8.4"] },
    { "id": 16, "tasks": ["9.1"] }
  ]
}
```
