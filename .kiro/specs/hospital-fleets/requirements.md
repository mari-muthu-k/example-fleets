# Requirements Document

## Introduction

`hospital_fleets` is a new ROS 1 Noetic demo fleet in `hospital_fleets/`, next to `my_hospital_fleet/` (which stays untouched). It is the "before" half of a doctor-ros demo. Three uncoordinated service robots share the AWS hospital world, where one corridor has been narrowed so only one cart fits. Each robot plans on its own with the standard amcl and move_base stack, so the robots deadlock or collide in the corridor on every run. A later task, outside this spec, will use doctor-ros to migrate the fleet to ROS 2 Jazzy and Open-RMF. This spec therefore also requires machine-readable corridor and station data for that migration, and a `corridor_watch` node that produces before/after numbers.

Reused from `my_hospital_fleet/`: Dockerfile, AWS hospital world, cart URDF, amcl and move_base config, `mission_runner.py`, `fleet_monitor.py`, `build_map.py`. The cargo/items logic is skipped.

## Glossary

- **Fleet**: The `hospital_fleets/` folder, a self-contained ROS 1 Noetic fleet with its own Docker image, ROS master, Gazebo simulator, robots and catkin package.
- **Cart**: One of the 3 simulated robots, using the cart URDF reused from `my_hospital_fleet/`, with a front-only lidar.
- **Corridor**: The narrowed service corridor, 6 to 8 m long and about 1 m clear width, built from added wall models in the AWS hospital world.
- **Corridor_Config**: A YAML file in the `hospital_fleets` package describing the Corridor: its two end stations, clear width, length, and a "one cart at a time" capacity of 1.
- **Station**: A named goal pose in a mission file. `corridor_west` and `corridor_east` are the Stations at the two Corridor ends.
- **Mission_Runner**: The per-Cart ROS node reused from `my_hospital_fleet/` that sends move_base goals from a mission file.
- **Start_Gate**: A shared start signal that every Mission_Runner waits for before sending its first goal.
- **Corridor_Watch**: The ROS node `corridor_watch` that detects and logs incidents and publishes a summary.
- **Incident**: A Deadlock, a Collision or an Aborted_Goal.
- **Deadlock**: Two or more Carts are inside the Corridor and none has made progress for `deadlock_timeout` seconds of sim time (default 30).
- **Collision**: A Gazebo contact between two Carts, or an overlap of two Cart footprints computed from `/gazebo/model_states`.
- **Aborted_Goal**: A move_base goal that ends with status ABORTED.
- **Trip**: One complete traversal of the Corridor by one Cart from one end Station to the other.
- **Stuck_Time**: Total sim time during which at least one Cart is inside the Corridor without making progress.
- **Run**: One `docker compose up` of the Fleet with `GUI=false`, from container start until `docker compose down`.
- **Developer**: The person or agent delivering the Fleet.

## Requirements

### Requirement 1: Fleet packaging

**User Story:** As a demo maintainer, I want the fleet to follow the root README rules, so that it runs beside other fleets without clashing.

#### Acceptance Criteria

1. THE Fleet SHALL use the compose project name `hospital_fleets`, the image tag `hospital_fleets:noetic` and the catkin package name `hospital_fleets`, with no other project name, image tag or package name defined in any Fleet file.
2. THE Fleet SHALL prefix the `container_name` of every service in `docker-compose.yaml` with `hospital_fleets_`, and SHALL define no `ports` mapping for any service, so that zero host ports are published.
3. THE Fleet SHALL contain the files `docker-compose.yaml`, `Dockerfile`, `.env`, `.env.example` and `README.md`, and the directory `src/hospital_fleets/`, all located under `hospital_fleets/` at the repository root, following the layout in the root `README.md`.
4. THE root `README.md` SHALL contain exactly one row for the Fleet in its fleets table, giving the name `hospital_fleets` and a link to the `hospital_fleets/` directory.
5. THE Fleet SHALL leave `my_hospital_fleet/` unchanged, with no file or directory under it added, modified, renamed or deleted, as verified by an empty `git diff` and no untracked files for that path.
6. WHEN `docker compose up --build` is run in `hospital_fleets/` with `GUI=false` and no display server or `DISPLAY` variable available, THE Fleet SHALL have Gazebo, the ROS master and the three Carts all in the running state within 300 seconds of the command starting.

### Requirement 2: Narrow corridor world

**User Story:** As a demo author, I want a corridor only one cart wide in the hospital world, so that head-on meetings cannot be passed.

#### Acceptance Criteria

1. THE Fleet SHALL provide the AWS hospital world plus wall models that narrow one existing corridor into the Corridor, with a length between 6.0 m and 8.0 m and a clear width between 0.9 m and 1.1 m measured between the inner faces of the opposing walls along the full Corridor length.
2. THE Corridor SHALL be the only route between the west side and the east side of the world, so that with the Corridor blocked no path of free space wide enough for a Cart exists between a point in the west main corridor and a point in the east main corridor.
3. WHEN the map is generated with `build_map` from the narrowed world, THE Fleet SHALL provide a map in which every added wall appears as occupied cells, so that amcl and move_base treat the Corridor walls as obstacles.
4. THE Fleet SHALL provide a world in which the clear width of the Corridor is less than the combined widest-footprint width of two Carts, so that two Carts cannot pass each other inside the Corridor.
5. IF a single Cart is commanded to traverse the Corridor from one joined area to the other, THEN THE Fleet SHALL allow the Cart to complete the traversal without colliding with a wall, so that the Corridor remains passable for one Cart.

### Requirement 3: Corridor description for later migration

**User Story:** As a doctor-ros user, I want the corridor and its end stations in files, so that fleet mode can later turn them into Open-RMF waypoints and lanes.

#### Acceptance Criteria

1. THE Corridor_Config SHALL state the map-frame pose of each of the two end Stations as x and y in metres and yaw in radians, the clear width in metres (greater than 0 and at most 10.0), the length in metres (greater than 0 and at most 200.0), and a capacity of exactly 1 cart at a time.
2. THE Fleet SHALL define the Stations `corridor_west` and `corridor_east` in the mission files, with x and y equal to the corresponding end poses in the Corridor_Config within 0.01 m and yaw within 0.01 rad.
3. WHEN the Corridor_Watch starts, THE Corridor_Watch SHALL read the Corridor bounds from the Corridor_Config instead of hard-coded values.
4. IF the Corridor_Config is missing, unreadable, or lacks any value required by criterion 1 or has a value outside its stated range, THEN THE Corridor_Watch SHALL refuse to start, SHALL indicate the missing or invalid field in an error message, and SHALL NOT fall back to default bounds.
5. IF the pose of `corridor_west` or `corridor_east` in the mission files differs from the Corridor_Config by more than the tolerance in criterion 2, THEN THE Fleet SHALL refuse to load the mission files and SHALL indicate in an error message which Station differs.

### Requirement 4: Uncoordinated robots

**User Story:** As a demo author, I want three robots that each plan alone, so that the failures come from normal ROS 1 navigation behaviour.

#### Acceptance Criteria

1. WHEN the Fleet is launched, THE Fleet SHALL start exactly three Carts, each in its own distinct namespace, with exactly one amcl node and one move_base node per Cart, using ROS 1 Noetic, rospy, catkin and XML launch files.
2. WHEN the Fleet is launched, THE Fleet SHALL load the amcl and move_base parameters of every Cart from the files reused from `my_hospital_fleet/config/`, with the move_base default recovery behaviours enabled (parameter `recovery_behavior_enabled` true) and no parameter value overridden to disable them.
3. THE Fleet SHALL contain no node, topic or service that shares plans between Carts, reserves the Corridor, or arbitrates Corridor access between Carts.
4. THE Fleet SHALL contain no code that forces a Deadlock, Collision or Aborted_Goal to occur, including code that publishes velocity commands, goals or poses on behalf of a Cart other than that Cart's own move_base and its mission goal sender.
5. IF a Cart's move_base or amcl node exits or fails to start, THEN THE Fleet SHALL leave the other two Carts running unchanged and SHALL NOT restart or reconfigure them on behalf of the failed Cart.
6. IF a file reused from `my_hospital_fleet/config/` is missing or cannot be parsed at launch, THEN THE Fleet SHALL fail the launch of the affected Cart, report an error naming the missing or unparsable file on the console, and SHALL NOT substitute default values for that file.

### Requirement 5: Reproducible head-on meeting

**User Story:** As a demo author, I want the same failure on every run, so that before/after numbers are comparable.

#### Acceptance Criteria

1. WHEN every Cart has localized and every Mission_Runner reports ready, THE Start_Gate SHALL release all Mission_Runners within 1 s of sim time of each other.
2. IF any Cart has not localized or any Mission_Runner has not reported ready within 120 s of sim time after launch, THEN THE Start_Gate SHALL withhold the release, keep all Mission_Runners idle, and report an error identifying each Cart or Mission_Runner that is not ready.
3. WHEN the Start_Gate releases, THE Mission_Runner of each Cart SHALL start a looping mission through the Corridor, with exactly two Carts travelling in opposite directions and the third Cart travelling in the same direction as one of those two.
4. THE mission files SHALL give start poses and goal timing such that two Carts enter the Corridor from opposite ends and meet head-on inside it within 60 s of sim time after the Start_Gate release, on every run, with the meeting time varying by no more than 5 s of sim time between runs.
5. THE mission files SHALL give the third Cart a path that makes it queue behind one of the two meeting Carts at a Corridor end, stopped within 3 m of the meeting Cart's rear, within 60 s of sim time after the Start_Gate release.
6. WHEN a Mission_Runner completes its last goal, THE Mission_Runner SHALL restart the mission from its first goal within 2 s of sim time.

### Requirement 6: Incident detection

**User Story:** As a demo author, I want incidents detected and logged with sim time, so that I can show what went wrong.

#### Acceptance Criteria

1. WHEN a Deadlock begins, THE Corridor_Watch SHALL log exactly one line containing the sim time in seconds, the word `DEADLOCK` and the names of all Carts involved in the Deadlock.
2. WHEN a Collision occurs, THE Corridor_Watch SHALL log exactly one line containing the sim time in seconds, the word `COLLISION` and the names of the two Carts, detecting the Collision from Gazebo contacts or from footprint overlap computed from `/gazebo/model_states`.
3. WHEN move_base reports an Aborted_Goal for a Cart, THE Corridor_Watch SHALL log exactly one line containing the sim time in seconds, the word `ABORTED` and the name of that Cart.
4. WHEN a Cart finishes a Trip, THE Corridor_Watch SHALL increase the Trip count by exactly 1.
5. THE Corridor_Watch SHALL read the Deadlock timeout, in seconds, from the ROS parameter `deadlock_timeout`.
6. IF the `deadlock_timeout` parameter is missing, not numeric, or not greater than 0, THEN THE Corridor_Watch SHALL use a default of 30 seconds and log one warning line stating that the default is in use.
7. WHILE an Incident remains in progress, THE Corridor_Watch SHALL NOT log additional lines for that Incident on later update cycles, and SHALL log a new line only if the Incident ends and a new Incident of the same type begins.
8. IF the sim time is unavailable when an Incident is detected, THEN THE Corridor_Watch SHALL still log the Incident line, with the sim time field marked as unavailable.

### Requirement 7: Summary output

**User Story:** As a demo author, I want a running summary on a topic and in the log, so that before and after runs give comparable numbers.

#### Acceptance Criteria

1. WHILE the Corridor_Watch is running, THE Corridor_Watch SHALL publish a summary on the topic `/corridor_watch/summary` once every 1 s of sim time (tolerance ±0.5 s), containing the cumulative Trip count since start as a non-negative integer, the cumulative count of each Incident type as a non-negative integer, and the cumulative Stuck_Time in seconds of sim time with 0.1 s resolution.
2. WHILE the Corridor_Watch is running, THE Corridor_Watch SHALL print a summary to the log once every 10 s of sim time (tolerance ±1 s), with the same Trip count, Incident type counts and Stuck_Time as the most recent summary published on `/corridor_watch/summary`.
3. WHEN the Fleet is shut down, THE Corridor_Watch SHALL print a final summary to the log within 2 s of receiving the shutdown signal, containing the final Trip count, the final count of each Incident type and the final Stuck_Time.
4. WHEN the Corridor_Watch starts and no Trip or Incident has been observed, THE Corridor_Watch SHALL publish and log a summary with the Trip count, every Incident type count and the Stuck_Time all equal to 0.
5. IF sim time is not available, THEN THE Corridor_Watch SHALL stop publishing and logging periodic summaries, print one log message indicating that sim time is unavailable, and retain its cumulative counts and Stuck_Time unchanged until sim time resumes.

### Requirement 8: Demo README

**User Story:** As a demo viewer, I want a short README, so that I can run the demo and read its output.

#### Acceptance Criteria

1. THE `hospital_fleets/README.md` SHALL describe what the demo shows in a section of at most 5 sentences, followed by a before/after story consisting of one "before" description and one "after" description of the Fleet's behavior in the Corridor, each at most 3 sentences.
2. THE `hospital_fleets/README.md` SHALL give two separate copy-pasteable command blocks, one to run the Fleet with a GUI and one to run the Fleet without a GUI, and SHALL list the prerequisites that must be in place before either command is run.
3. THE `hospital_fleets/README.md` SHALL give a numbered list of at most 6 steps to point the Gazebo camera at the Corridor, where the final step states that the Corridor is visible in the Gazebo view.
4. THE `hospital_fleets/README.md` SHALL show one example Corridor_Watch output copied from an actual run and SHALL explain every field of the summary in that example, giving for each field its name, its meaning, and its unit where the field has one.
5. THE `hospital_fleets/README.md` SHALL NOT exceed 150 lines.

### Requirement 9: Acceptance run

**User Story:** As a demo maintainer, I want proof that the failure repeats, so that the demo can be trusted.

#### Acceptance Criteria

1. WHEN the Fleet is started with `GUI=false` using `docker compose up` from a fresh container state, THE Corridor_Watch SHALL log at least one `DEADLOCK` entry within 180 s of sim time after container start.
2. WHEN acceptance criterion 9.1 is executed in two consecutive Runs, each beginning with a fresh `docker compose up` (previous containers removed, no state carried over), THE Corridor_Watch SHALL log at least one `DEADLOCK` entry within 180 s of sim time in each of the two Runs.
3. IF a Run reaches 180 s of sim time after container start without a `DEADLOCK` entry from the Corridor_Watch, THEN THE acceptance run SHALL be recorded as failed, and THE delivery report SHALL state which Run failed and include that Run's Corridor_Watch output.
4. WHEN both Runs have finished, THE delivery report SHALL include the complete, unedited Corridor_Watch output of each Run, labelled Run 1 and Run 2, with each `DEADLOCK` entry and its sim-time timestamp visible.

### Requirement 10: Git delivery

**User Story:** As a reviewer, I want the work on its own branch with a pull request, so that I can review it before merging.

#### Acceptance Criteria

1. WHEN the Developer commits work, THE Developer SHALL create the commit on the branch `hospital-fleets`, with a commit message of 1 to 72 characters, all lowercase, on a single line, and with no trailer lines (for example no "Co-authored-by" or "Signed-off-by").
2. WHEN all work for the project is committed, THE Developer SHALL push the branch `hospital-fleets` to the remote repository.
3. WHEN the branch `hospital-fleets` has been pushed, THE Developer SHALL open exactly one pull request with `hospital-fleets` as the source branch and the repository's default branch as the target, and SHALL leave the pull request in the open, unmerged state.
4. IF the push or the pull request creation fails, THEN THE Developer SHALL report the failure to the user, keep all local commits on `hospital-fleets` unchanged, and not merge or force-push any branch.
