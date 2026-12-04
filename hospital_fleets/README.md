# Hospital corridor fleet

A ROS 1 (Noetic) demo of two service carts sharing one single-lane corridor in the
[AWS RoboMaker hospital world](https://github.com/aws-robotics/aws-robomaker-hospital-world).
The corridor is the only west-east route and has room for one cart at a time. `linen_bot`
drives west to east while `meal_bot` drives east to west, so the carts meet head-on
inside it. Each cart plans on its own with `move_base`, so nothing arbitrates who enters, and
a `corridor_watch` node counts the resulting deadlocks, collisions and trips.

Carts: `linen_bot` (west to east), `meal_bot` (east to west).

## Before and after

**Before (this demo).** Every cart plans alone. When `linen_bot` and `meal_bot` meet in the
corridor, neither can pass or back out, so both get stuck and `corridor_watch` logs a `DEADLOCK`.

**After (a later step).** The fleet is migrated to ROS 2 Jazzy and Open-RMF with the `doctor-ros`
power, which is not part of this task. The migration reads `config/corridor_config.yaml` and the
station names `corridor_west` and `corridor_east`, so Open-RMF can schedule one cart at a time through the corridor.

## Prerequisites

- Docker with Docker Compose v2. Compose reserves an NVIDIA GPU for the Gazebo container, so the NVIDIA container toolkit is needed.
- For the GUI: a display. `.env` defaults to Docker Desktop on Windows (WSLg). On a Linux host
  set `DISPLAY=:0` and `X11_SOCKET_DIR=/tmp/.X11-unix` in `.env` and run `xhost +local:docker` once.
- `.env` exists (`cp .env.example .env`). It sets `GUI=true`.

## Run

With the Gazebo GUI (uses `GUI` from `.env`, default `true`):

```bash
cd hospital_fleets
docker compose up --build
```

Without a GUI:

```bash
cd hospital_fleets
GUI=false docker compose up --build   # PowerShell: $env:GUI="false"; docker compose up --build
```

Stop and remove the containers with `docker compose down`.

## Two-machine demo (Windows + Mac)

All containers use `rmw_zenoh_cpp`. The Windows machine runs Gazebo Harmonic (server and GUI), the
`ros_gz_bridge` of each robot and the `rmw_zenohd` router on port 7447. The Mac runs Nav2 and the
mission of `linen_bot` and `meal_bot`, Open-RMF (schedule, fleet adapter from `migration/fleet/rmf`,
dispatcher) and `corridor_watch`, and connects to `tcp/${WINDOWS_IP}:7447`. Needs Docker Compose 2.24 or newer.

1. Windows: allow inbound TCP 7447 in the firewall, then start it first:

   ```powershell
   docker compose -f docker-compose.yaml -f compose.windows.yaml up --build
   ```

2. Mac: start with the Windows machine's LAN address:

   ```bash
   WINDOWS_IP=192.168.1.50 docker compose -f docker-compose.yaml -f compose.mac.yaml up --build
   ```

3. Check the link from the Mac: `docker exec hospital_fleets_corridor_watch bash -c "source /opt/ros/jazzy/setup.bash && ros2 topic list"` lists `/clock` and `/map`.
   Watch the corridor with `docker logs -f hospital_fleets_corridor_watch`.

## Open-RMF run
Open-RMF dispatches the trips instead of `mission_runner`. `DOCTOR_ROS_RMF_MODE=1` (set by `migration/fleet/rmf/docker-compose.rmf.yml`) switches off `mission_runner` and `start_gate`. In this mode `corridor_watch` gets no `mission/goal` messages, because only `mission_runner` publishes them.
1. Windows (Gazebo and router), unchanged:
   ```powershell
   docker compose -f docker-compose.yaml -f compose.windows.yaml up --build
   ```
2. Mac (Nav2 and Open-RMF). `compose.mac.yaml` goes last so its Zenoh settings win:
   ```bash
   WINDOWS_IP=192.168.1.50 docker compose -f docker-compose.yaml -f migration/fleet/rmf/docker-compose.rmf.yml -f compose.mac.yaml up --build
   ```
3. Send both corridor trips at once (linen_bot west to east, meal_bot east to west):
   ```bash
   WINDOWS_IP=192.168.1.50 docker compose -f docker-compose.yaml -f migration/fleet/rmf/docker-compose.rmf.yml -f compose.mac.yaml exec rmf-fleet-manager bash -lc "source /opt/ros/jazzy/setup.bash && python3 /rmf/dispatch.py linen_bot=corridor_east meal_bot=corridor_west"
   ```
   
   Two-machine RMF dispatch with bay swap (uses the east_bay and west_bay waypoints added to resolve head-ons):
   ```bash
   WINDOWS_IP=192.168.1.50 docker compose -f docker-compose.yaml -f migration/fleet/rmf/docker-compose.rmf.yml -f compose.mac.yaml exec rmf-fleet-manager bash -lc "source /opt/ros/jazzy/setup.bash && python3 /rmf/dispatch.py linen_bot=east_bay meal_bot=west_bay"
   ```

## Point the Gazebo camera at the corridor

The corridor centre is at about (0, -14.6) in the world and runs along x from -3.5 to 3.5.

1. Start the fleet with the GUI (first command block above) and wait for the Gazebo window.
2. In the left panel open the **World** tab and expand **GUI**, then **camera**, then **pose**.
3. Set `x` to `0`, `y` to `-14.6` and `z` to `14`.
4. Set `roll` to `0`, `pitch` to `1.5708` (looking straight down) and `yaw` to `0`.
5. Press Enter after each value and scroll to zoom in if the walls look small.
6. The corridor, a 7 m by 0.95 m lane in the middle of the view, is now visible in the Gazebo view.

(`gz camera` in Gazebo 11 can only follow a model, not set a pose, so use the GUI fields above.)

## Corridor watch

`corridor_watch` only observes. Read its log with:

```bash
docker logs -f hospital_fleets_corridor_watch
```

Every line starts with `[corridor_watch]` and carries a sim-time stamp `t=<seconds>s`:

| Line | Meaning |
|---|---|
| `SUMMARY t=... trips=.. deadlocks=.. collisions=.. aborted_goals=.. stuck_time=..s` | logged every 10 s of sim time, and once at start with all zeros |
| `DEADLOCK <carts in corridor> (queued: <carts>)` | a new deadlock was detected (`(queued: ...)` only appears when carts are queued) |
| `COLLISION <cart> <cart>` | two cart footprints started to overlap |
| `ABORTED <cart>` | `move_base` aborted a goal of that cart |
| `FINAL SUMMARY ...` | same fields as `SUMMARY`, at shutdown |

The same numbers are published every sim second on `/corridor_watch/summary`
(`hospital_fleets/CorridorSummary`). Summary fields:

| Field | Meaning | Unit |
|---|---|---|
| `trips` | carts that entered the corridor at one end and left at the other | count |
| `deadlocks` | deadlocks detected, each counted once when it starts | count |
| `collisions` | cart-pair footprint overlaps, each counted once when it starts | count |
| `aborted_goals` | `move_base` goals that ended as aborted, across all carts | count |
| `stuck_time` | sim time during which at least one cart was stuck (no progress for 30 s) | seconds (sim time) |

### Example output (run 1)

Recorded when the demo still had a third cart, `waste_bot`, which queued behind `linen_bot`.
The head-on deadlock between `linen_bot` and `meal_bot` is the same with two carts.

Lines copied unchanged from one `GUI=false` run (only the `start_gate` and `corridor_watch` lines):

```text
[INFO] [1795967531.902363, 7.529000]: [corridor_watch] SUMMARY t=7.5s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967535.112109, 10.072000]: start_gate: all 3 carts localized and ready, released
[INFO] [1795967543.009536, 17.541000]: [corridor_watch] SUMMARY t=17.5s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967553.614285, 27.555000]: [corridor_watch] SUMMARY t=27.6s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967564.316444, 37.597000]: [corridor_watch] SUMMARY t=37.6s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967575.466460, 47.604000]: [corridor_watch] SUMMARY t=47.6s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967586.341798, 57.610000]: [corridor_watch] SUMMARY t=57.6s trips=0 deadlocks=0 collisions=0 aborted_goals=0 stuck_time=0.0s
[INFO] [1795967592.379804, 63.404000]: [corridor_watch] t=63.4s DEADLOCK linen_bot, meal_bot
[INFO] [1795967596.824263, 67.632000]: [corridor_watch] SUMMARY t=67.6s trips=0 deadlocks=1 collisions=0 aborted_goals=0 stuck_time=4.3s
[INFO] [1795967607.508222, 77.649000]: [corridor_watch] SUMMARY t=77.6s trips=0 deadlocks=1 collisions=0 aborted_goals=0 stuck_time=14.3s
```

The two numbers in `[wall, sim]` are wall-clock and sim seconds. `start_gate` released the carts at
t=10.1 s. `linen_bot` and `meal_bot` met head-on in the corridor at about t=34 s (x of about 0.2 and 2.05)
and `waste_bot` queued about 1.8 m behind `linen_bot`. `move_base` ran its normal recovery (the
local planner failed, it cleared the costmaps, and rotate recovery refused because of a potential
collision). With no progress for `deadlock_timeout` = 30 s, `corridor_watch` logged `DEADLOCK` at
t=63.4 s, `deadlocks` went to 1 and `stuck_time` kept growing. `trips`, `collisions` and
`aborted_goals` stay 0 because no cart got through, touched another or had a goal aborted.

## Rebuilding the map and checking the only route

The map in `maps/` already includes the corridor. Rebuild it only if you change the world:

```bash
docker compose stop gazebo-hospital-sim linen-bot meal-bot corridor-watch
docker compose run --rm --use-aliases --no-deps gazebo-hospital-sim \
  bash -c "source /root/catkin_ws/devel/setup.bash && roslaunch hospital_fleets build_map.launch.xml"
```

The run ends with `REQUIRED process ... has died!`, which is expected once the map is written.
Then check that the corridor is the only west-east route (needs `numpy` and `scipy`):

```bash
python3 src/hospital_fleets/scripts/check_only_route.py
```

It exits 0 when the corridor is the only route and 1 when another route exists.
