# Design Document

## Overview

`hospital_fleets/` is a new, self-contained ROS 1 Noetic fleet, sibling to `my_hospital_fleet/`, which it does not touch. It reuses `my_hospital_fleet/`'s Dockerfile, AWS hospital world, cart URDF, amcl/move_base config, `mission_runner.py`, `fleet_monitor.py` and `build_map.py` as-is or with minimal parameterization, and drops the cargo/items logic entirely (no `hospital_logistics.py`, no `items.yaml`).

The only new pieces are:

1. **World geometry**: wall models added to the AWS hospital world that narrow one existing corridor to ~1 m clear width (the Corridor), plus a regenerated map.
2. **`corridor_config.yaml`**: machine-readable Corridor bounds and station poses, read by `corridor_watch` and cross-checked against the mission files. This is the artifact the later doctor-ros/Open-RMF migration will read.
3. **Mission files** for three carts with named `corridor_west` / `corridor_east` stations and timing chosen so two carts meet head-on in the Corridor and the third queues behind one of them, every run.
4. **A `start_gate` node** that releases all three `mission_runner` instances together once every cart has localized.
5. **A `corridor_watch` node** that classifies Deadlock / Collision / Aborted_Goal incidents from `/gazebo/model_states` and move_base goal status, counts Trips, and publishes/logs a running summary.

Nothing coordinates the carts at runtime. Each cart runs its own unmodified `amcl` + `move_base` + `mission_runner`; `corridor_watch` only observes.

## Architecture

```mermaid
graph TB
    subgraph "gazebo-hospital-sim container"
        GZ[Gazebo + AWS hospital world<br/>+ Corridor wall models]
        MAP[map_server<br/>maps/hospital.yaml]
    end

    subgraph "linen-bot / meal-bot / waste-bot containers (one each)"
        AMCL[amcl]
        MB[move_base]
        MR[mission_runner.py<br/>reused, unmodified]
    end

    subgraph "corridor-watch container"
        SG[start_gate.py]
        CW[corridor_watch.py]
    end

    GZ -->|/gazebo/model_states| CW
    GZ -->|/clock| CW
    GZ -->|/clock| SG
    MAP -->|/map| AMCL
    AMCL --> MB
    MB -->|cmd_vel| GZ
    MR -->|move_base goals| MB
    SG -->|mission/start_gate release, per cart namespace| MR
    MB -->|move_base/status ABORTED| CW
    CorridorConfig[corridor_config.yaml] -.read at startup.-> CW
    CorridorConfig -.cross-checked at launch.-> MR
```

Containers (one compose project `hospital_fleets`):

- `ros-master` — reused pattern from `my_hospital_fleet/`, `roscore` only.
- `gazebo-hospital-sim` — AWS hospital world + Corridor walls + `map_server`.
- `linen-bot`, `meal-bot`, `waste-bot` — one cart each (bodies and colours as in `my_hospital_fleet`: linen_bot 0.70 x 0.50 Blue, meal_bot 0.60 x 0.48 Orange, waste_bot 0.55 x 0.44 Red), namespaced, running `robot.launch` (reused robot.launch, with the cargo/items parts removed since there is no logistics module).
- `corridor-watch` — one container running `start_gate.py` and `corridor_watch.py`, both reading `corridor_config.yaml`.

Compose/package naming follows Requirement 1 exactly: project `hospital_fleets`, image `hospital_fleets:noetic`, catkin package `hospital_fleets`, every `container_name` prefixed `hospital_fleets_`, no `ports` mapping.

## Components and Interfaces

### Corridor world and map (Requirement 2)

All coordinates below are in the map frame, which equals the Gazebo world frame (verified against `my_hospital_fleet/src/my_hospital_fleet/maps/hospital.pgm`, resolution 0.05, origin [-15, -33]).

The Corridor is the horizontal passage between the 2nd and 3rd centre blocks ("gap B"). It joins the west main corridor (x -6.5..-3.5) and the east main corridor (x 3.5..6.5). The existing walls enclose it from y=-13.0 (underside of the 2nd block) to y=-16.0 (top of the 3rd block), for x from -3.5 to 3.5: 7.0 m long, about 2.9 m wide, free of obstacles. (The passage between blocks 1 and 2 at y -7..-10 has a box obstacle at about (1.05, -8.6) and is closed instead, see below.)

Two solid liner boxes (height 2.5 m, x -3.5..3.5, so 7.0 m long) narrow it to 0.95 m clear:

- `corridor_liner_north`: covers y -13.0..-14.125, centre (0, -13.5625), size 7.0 x 1.125.
- `corridor_liner_south`: covers y -15.075..-16.15, centre (0, -15.6125), size 7.0 x 1.075.

Clear width is 0.95 m, centreline y=-14.6. A Cart's widest footprint is 0.50 m body + 0.02 m margin each side = 0.54 m, so two carts need 1.08 m and cannot pass (2.4), while one cart (0.54 m) can (2.5).

#### Closing the other routes (Requirement 2.2)

Five barrier wall models (height 2.5 m, named `renovation_barrier_*`, each with a "closed for renovation" sign texture or label) make the Corridor the only route between west and east:

| Model | x range | y range | Centre | Size | Closes |
|---|---|---|---|---|---|
| `renovation_barrier_nw` | -6.6..-3.4 | -0.1..0.7 | (-5.0, 0.3) | 3.2 x 0.8 | north end of the west corridor, against the north hall |
| `renovation_barrier_ne` | 3.4..6.6 | -0.1..0.7 | (5.0, 0.3) | 3.2 x 0.8 | north end of the east corridor |
| `renovation_barrier_sw` | -12.6..-3.4 | -22.9..-22.7 | (-8.0, -22.8) | 9.2 x 0.2 | west corridor and west wing south doorway, against the south hall |
| `renovation_barrier_se` | 3.4..12.6 | -22.9..-22.7 | (8.0, -22.8) | 9.2 x 0.2 | east side, against the south hall |
| `renovation_barrier_gap_a` | -0.1..0.1 | -10.1..-7.0 | (0, -8.55) | 0.2 x 3.1 | the other horizontal passage between blocks 1 and 2 |

All were verified with a flood-fill on the map (cart inflation 0.3 m): west and east are disconnected with the corridor plugged and connected with it open. They are also disconnected at 0.1 m inflation.

#### World setup and map

The 7 new models (2 liners + 5 barriers) live in `worlds/hospital_fleets.world`, a small world file that `<include>`s the AWS hospital world and adds the models. This is simpler than spawning from a launch step, because `my_hospital_fleet/hospital_sim.launch` already includes `aws_robomaker_hospital_world`'s `hospital.launch`; the new `hospital_sim.launch` only passes `world_name` pointing at this file.

The map is regenerated with the reused `build_map.py` / `build_map.launch`, unchanged except for its bounds/output path. `build_map` must be re-run after adding the models; because it ray-traces real Gazebo geometry, the liners and barriers then appear as occupied cells with no code change.

#### `scripts/check_only_route.py`

One script, no test suite. It loads the generated map (`hospital.yaml`/`.pgm`) and flood-fills free cells with cart inflation 0.3 m, from a point in the west main corridor to a point in the east main corridor, using the coordinates above:

1. With the Corridor plugged (a temporary filled rectangle x -3.5..3.5, y -16.15..-13.0), west and east must be disconnected, also at 0.1 m inflation. Otherwise it exits non-zero.
2. With the Corridor open, west and east must be connected. Otherwise it exits non-zero.

It is run in the acceptance steps after `build_map`.

### `corridor_config.yaml` (Requirement 3)

Located at `src/hospital_fleets/config/corridor_config.yaml`:

```yaml
corridor:
  width: 0.95         # m, clear width, 0 < width <= 10.0
  length: 7.0         # m, 0 < length <= 200.0
  capacity: 1         # carts at a time, always 1
stations:             # map frame, metres / radians; 1.5 m outside each mouth, in the main N-S corridors
  corridor_west: {x: -5.0, y: -14.6, yaw: 0.0}
  corridor_east: {x:  5.0, y: -14.6, yaw: 3.14159}
```

This is the artifact Requirement 3 exists for: a later Open-RMF migration reads `corridor.width`/`capacity` to build a one-lane waypoint graph, and `stations.*` to place Open-RMF waypoints at the same poses used here.

`CorridorConfig` (a small pure module, `corridor_config.py`) loads and validates this file: all four corridor fields present and in range, both stations present with numeric x/y/yaw. It is imported by both `corridor_watch.py` and a `check_stations.py` launch-time check:

- `corridor_watch` calls `CorridorConfig.load(path)` at startup; on any `ValidationError` it logs the specific missing/invalid field and exits non-zero rather than starting with defaults (3.4 — see Error Handling).
- `check_stations.py` runs once at launch (invoked from the `hospital_fleets.launch` top-level file, before robots are spawned) and compares each mission file's `corridor_west`/`corridor_east` station pose against `CorridorConfig`'s station pose, within 0.01 m / 0.01 rad; on mismatch it exits non-zero naming the differing station, which fails the launch (3.5 — see Error Handling).

### Mission files (Requirements 4, 5)

Three mission files, one per cart, in `config/missions/`: `linen_bot.yaml`, `meal_bot.yaml`, `waste_bot.yaml`. Each is the same reused `mission_runner.py` format (`stations`, `route`, `loop`, timing fields) with the cargo-related fields (`pickup`/`dropoff`/`items_file`) omitted — `mission_runner.py` already treats these as optional, so no code change is needed there, only lighter mission files and dropping the `items_file` param from `robot.launch`.

Both `corridor_west` and `corridor_east` appear in every mission file's `stations` map, with x/y/yaw copied from `corridor_config.yaml` (checked by `check_stations.py` above).

- `linen_bot` loops `corridor_west → corridor_east → corridor_west`, entering from `corridor_west` going east.
- `meal_bot` loops `corridor_east → corridor_west → corridor_east`, entering from `corridor_east` going west, so `linen_bot` and `meal_bot` are the head-on pair.
- `waste_bot` also goes west to east (same direction as `linen_bot`), but is spawned and started so that it reaches the `corridor_west` end a little after `linen_bot` has already entered the Corridor, so it queues behind `linen_bot` rather than entering the narrow section.

Spawn points are chosen in the tasks and confirmed against the map when building. They must lie in the west and east main corridors near the stations. Starting values: `linen_bot` near (-5.0, -17.5), `waste_bot` near (-5.0, -20.5) (keep it above y=-21.5, clear of `renovation_barrier_sw` at y=-22.8), `meal_bot` near (5.0, -9.0).

`start_delay` (already a reused per-mission field) is tuned per cart — `linen_bot` and `meal_bot` close to 0 s, `waste_bot` a few seconds later — combined with each cart's spawn distance from its first goal, so that: `linen_bot` and `meal_bot` enter the Corridor from opposite ends and meet head-on inside it within 60 s of the Start_Gate release, and `waste_bot` arrives at the `corridor_west` end and stops within 3 m of `linen_bot`'s rear within the same 60 s window. These are plain numeric choices in YAML, not new logic; they are tuned empirically against the acceptance run (Requirement 9) and documented with their reasoning as comments in the mission files.

`mission_runner.py`'s existing restart-on-completion behavior (loop) already satisfies 5.6 without change.

### `start_gate` (Requirement 5.1–5.2)

New node `start_gate.py`, one instance in the `corridor-watch` container. Each cart's `mission_runner` is wrapped by a one-line addition (a `rospy.wait_for_message` on `/start_gate/go` before the existing `run()` loop begins) — the smallest possible change to the reused script, kept behind a `use_start_gate` param so is additive, not reused-file-modifying in a way that breaks existing behavior. `start_gate.py`:

1. Subscribes to each cart's `amcl_pose` (to detect localized) and a `ready` latched topic each `mission_runner` publishes once its `move_base` client is up.
2. Once every cart is localized and ready, publishes `/start_gate/go` (latched) — all three `mission_runner`s receive it within the same ROS message cycle, well under 1 s of sim time apart (5.1).
3. If 120 s of sim time pass without every cart ready, logs one error line per not-ready cart/node and does not publish `/start_gate/go` (5.2 — see Error Handling).

### `corridor_watch` (Requirements 6, 7)

New node `corridor_watch.py`. Subscribes to `/gazebo/model_states`, `/clock`, each cart's `move_base/status`, and reads `corridor_config.yaml` via `CorridorConfig` at startup.

Internally it is organized as a thin ROS wrapper around three pure, independently testable pieces (this split is what makes the property tests in Testing Strategy possible without mocking ROS):

- **`corridor_axis.py`**: given `CorridorConfig`'s two station poses, defines the corridor's along-axis unit vector and a function `progress(pose) -> float` = the scalar projection of `(pose.xy - corridor_west.xy)` onto that axis, oriented so it increases toward `corridor_east`. Also exposes `inside_corridor(pose) -> bool` using the corridor length/width band around the axis.
- **`deadlock_tracker.py`**: a pure state machine, one instance per cart, with `update(sim_t, progress, goal_direction) -> bool (now_stuck)`. It tracks, per cart, the best progress value seen so far **toward that cart's current goal direction** (east-bound carts track max `progress`, west-bound carts track min `progress`), and the sim time that best was last improved by more than `progress_epsilon` (default 0.05 m). A cart is "stuck" once `sim_t - last_improvement_t >= deadlock_timeout`. A Deadlock incident is open whenever ≥2 carts inside the Corridor are simultaneously stuck. This directly encodes the user's precision requirement: back-off (which reduces progress) or in-place rotation (which does not change `progress` at all, since rotation does not move the x/y used by the projection) never advance `last_improvement_t`; only a strictly-better-by-`epsilon` projection along the goal direction does.
- **`footprint_overlap.py`**: a pure function `overlap(pose_a, size_a, pose_b, size_b) -> bool` using oriented-rectangle (SAT) overlap on each cart's footprint (length/width from its URDF args, available as mission/launch params) at its current `/gazebo/model_states` pose.

`corridor_watch.py`'s ROS callback layer feeds live poses/time into these three pure modules each `/gazebo/model_states` tick, and turns their outputs into the required log lines and summary:

- Deadlock open→detected transition: log `<sim_t> DEADLOCK <cart_names>` once (6.1, 6.7).
- `footprint_overlap` true on a new cart pair → `<sim_t> COLLISION <cart_a> <cart_b>` once per contiguous overlap (6.2, 6.7); Gazebo `/gazebo/contacts` (if available) is treated as an equivalent, higher-priority signal for the same incident, not a separate one.
- `move_base/status` reporting `ABORTED` (new goal id) → `<sim_t> ABORTED <cart>` (6.3).
- Trip completion (a cart's `mission/status` reporting arrival at the opposite end station from where its current leg started) → `trip_count += 1` (6.4).
- `deadlock_timeout` is read once at startup from the ROS param `deadlock_timeout`, defaulting to 30 with a warning if missing/non-numeric/≤0 (6.5, 6.6 — see Error Handling).
- Every 1 s of sim time: publish `/corridor_watch/summary` (`hospital_fleets/CorridorSummary` with fields `trips`, `deadlocks`, `collisions`, `aborted_goals`, `stuck_time`). Every 10 s of sim time: log the same fields (7.1, 7.2). On shutdown: print a final summary within 2 s (7.3). At startup with nothing observed yet: all fields 0 (7.4).
- `stuck_time` accumulates, each tick, the sim-time delta while ≥1 cart inside the Corridor is stuck per `deadlock_tracker`, independent of whether that specific tick is the "first" tick of a Deadlock log line.

## Data Models

```yaml
# corridor_config.yaml — schema
corridor:
  width: float        # m, 0 < width <= 10.0
  length: float       # m, 0 < length <= 200.0
  capacity: 1         # always exactly 1
stations:
  corridor_west: {x: float, y: float, yaw: float}  # map frame, m / rad
  corridor_east: {x: float, y: float, yaw: float}
```

```python
# in-memory, corridor_config.py
@dataclass
class Station:
    x: float; y: float; yaw: float

@dataclass
class CorridorConfig:
    width: float
    length: float
    capacity: int
    west: Station
    east: Station
    # CorridorConfig.load(path) -> CorridorConfig, raises ConfigError(field, reason)
```

```python
# deadlock_tracker.py, per-cart state
@dataclass
class CartProgressState:
    best_progress: float       # signed, oriented toward that cart's current goal direction
    last_improved_t: float      # sim time of last improvement > epsilon
    stuck: bool
```

`CorridorSummary.msg` (new, in `hospital_fleets/msg/`):

```
int32 trips
int32 deadlocks
int32 collisions
int32 aborted_goals
float32 stuck_time
```

## Correctness Properties

*A property is a characteristic or behavior that should hold true across all valid executions of a system—essentially, a formal statement about what the system should do. Properties serve as the bridge between human-readable specifications and machine-verifiable correctness guarantees.*

Per the user's guidance, properties are kept few and focused on the two pure functions worth stress-testing: the deadlock-progress state machine and the footprint-overlap predicate, plus the Corridor_Config validator and station-pose matcher. Everything else (timing-dependent, infra, or simple error-edge behavior) is covered by the acceptance run or by brief qualitative description in Error Handling, not by property tests.

### Property 1: Back-off and rotation never count as progress

For any sequence of poses for a cart where each step is either (a) a strict improvement of more than `progress_epsilon` along that cart's goal direction, (b) a move backward along that direction (including a 0.3 m back-off), or (c) a pure rotation in place (no change in x/y), feeding that sequence into `deadlock_tracker.update` SHALL leave `last_improved_t` unchanged for every step classified (b) or (c), and SHALL update `last_improved_t` to the current step's sim time for every step classified (a).

**Validates: Requirements 6.1**

### Property 2: Deadlock timer fires exactly at the configured timeout

For any cart whose progress stops improving at sim time `t0`, `deadlock_tracker` SHALL report `stuck = False` for all sim times in `[t0, t0 + deadlock_timeout)` and `stuck = True` for all sim times `>= t0 + deadlock_timeout`, given no further improving update occurs.

**Validates: Requirements 6.1, 6.5**

### Property 3: Footprint overlap is symmetric and matches direct rectangle intersection

For any two cart poses and footprint sizes, `footprint_overlap.overlap(a, size_a, b, size_b) == overlap(b, size_b, a, size_a)`, and the result SHALL agree with an independent reference computation of oriented-rectangle intersection (e.g. via Shapely polygon intersection) on the same inputs.

**Validates: Requirements 6.2**

### Property 4: Corridor_Config validation accepts iff every field is present and in range

For any generated config dict that independently omits, mistypes, or sets out-of-range any subset of `{width, length, capacity, stations.corridor_west.{x,y,yaw}, stations.corridor_east.{x,y,yaw}}`, `CorridorConfig.load` SHALL raise an error naming a field that is in fact missing/invalid if and only if such a field exists, and SHALL return a `CorridorConfig` whose values equal the input if and only if every field is present and within its stated range.

**Validates: Requirements 3.1, 3.4**

### Property 5: Station match is a pure distance/angle comparison

For any two station poses and any tolerance, the station-matching check used at launch SHALL accept if and only if the Euclidean distance between the x/y pairs is ≤ the position tolerance and the absolute angular difference (wrapped to [-π, π]) between the yaws is ≤ the angle tolerance.

**Validates: Requirements 3.2, 3.5**

## Error Handling

These are simple, local checks in the code, each handled where the failure is detected; none gets a dedicated property or unit test beyond what Properties 1–5 already exercise incidentally.

- **3.4 Invalid/missing Corridor_Config**: `CorridorConfig.load` raises `ConfigError` naming the offending field; `corridor_watch.py` catches it at startup, logs the message, and calls `rospy.signal_shutdown` without starting — no default bounds are substituted.
- **3.5 Mismatched station pose**: `check_stations.py`, run once from the top-level launch file before any cart spawns, computes the Property 5 comparison for each mission file against `corridor_config.yaml`; on the first mismatch it prints which station/mission differs and exits non-zero, which (via `required="true"` in the launch file) aborts the whole launch.
- **4.5 A cart's amcl/move_base exits**: handled entirely by container-level restart policy (`restart: on-failure` scoped to that cart's own container only); no code in `corridor_watch` or other carts reacts to it.
- **4.6 Reused config file missing/unparsable**: `move_base_hospital.launch`/`robot.launch` already fail to launch a group when an included `rosparam file=...` path does not exist (roslaunch's own behavior); this is preserved unmodified — no new fallback defaults are introduced for `hospital_fleets`.
- **5.2 Start_Gate timeout**: after 120 s of sim time without full readiness, `start_gate.py` logs one line per cart/node not ready and simply never publishes `/start_gate/go`; all `mission_runner`s stay blocked on their `wait_for_message`.
- **6.6 Invalid `deadlock_timeout` param**: read once at startup with `rospy.get_param('deadlock_timeout', None)`; if `None`, non-numeric, or ≤0, `corridor_watch` logs one warning and uses 30.
- **6.8 Sim time unavailable when logging an incident**: the log-line formatter substitutes the literal text `unavailable` for the sim-time field rather than skipping the line.
- **7.5 Sim time unavailable for periodic summaries**: the periodic timer callback checks `rospy.Time.now().is_zero()` (no `/clock` yet) before publishing/logging; on first detecting this it prints one message and skips all further periodic publish/log calls until sim time resumes, while counters keep accumulating from other event-driven callbacks (which still fire from message receipt, not from the periodic timer).

## Testing Strategy

**Unit/example tests** (`rostest`-free, plain `pytest`, no ROS runtime needed, since the logic under test lives in pure modules):
- `check_stations.py` accept/reject on one matching and one mismatching fixture pair.
- `corridor_watch`'s trip-count increments by exactly 1 on one simulated trip-completion event.
- Summary is all-zero at startup; summary fields equal internal counters after one simulated update.
- One example each for the three log-line formats (`DEADLOCK`, `COLLISION`, `ABORTED`) matching the required content.

**Property-based tests** (a Python PBT library such as Hypothesis, ≥100 iterations each, tagged with the design property they check):
- Property 1 and Property 2 together as tests of `deadlock_tracker` (pure, no ROS dependency — Gazebo/move_base are not touched).
- Property 3 as a test of `footprint_overlap` against an independent rectangle-intersection reference.
- Property 4 as a test of `CorridorConfig.load`.
- Property 5 as a test of the station-pose matcher.

Tag format for each: `# Feature: hospital-fleets, Property {n}: {property title}`.

**Acceptance run** (Requirement 9, replaces broad integration suites): first re-run `build_map` and run `scripts/check_only_route.py` (must exit 0). Then two consecutive `GUI=false` `docker compose up` runs from a fresh container state, each expected to log at least one `DEADLOCK` line within ~3 minutes of sim time. This single end-to-end run is what actually proves Requirements 2, 4, 5 and the Gazebo/move_base/amcl-driven failure behavior — those requirements are not separately unit-tested, consistent with them being infra/timing-dependent rather than pure-logic properties.

No large unit test suite is planned beyond the above: the error-handling edge cases (3.4, 3.5, 4.5, 4.6, 6.6, 6.8, 7.5) are simple guard clauses, verified by code reading and by the behavior they produce during the acceptance run, not by a dedicated test per case.
