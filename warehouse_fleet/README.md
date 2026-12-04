# Warehouse fleet
A tiny ROS 1 (Noetic, Gazebo classic) fleet for trying `doctor-ros` in a few minutes.
Two robots, `picker_bot` and `packer_bot`, share one doorway in a 10 x 6 m room. A middle wall
at x = 0 has a single 0.8 m gap. Each robot starts at a dock on the west side, drives to a
drop-off on the east side and returns. Their routes cross in the doorway. Each robot plans on
its own with `move_base`, so nothing arbitrates who goes through first.

| Robot | Dock (west) | Drop-off (east) |
|---|---|---|
| `picker_bot` | (-4, 1) | (4, -1) |
| `packer_bot` | (-4, -1) | (4, 1) |

Packages in `src/`: `warehouse_description` (robot xacro), `warehouse_gazebo` (world, spawn),
`warehouse_navigation` (map, `map_server` + `amcl` + `move_base` per robot) and `warehouse_bringup`
(`warehouse.launch` and the mission node).

## Run the ROS 1 baseline
Headless (no display needed):
```bash
cd warehouse_fleet
GUI=false docker compose up --build   # PowerShell: $env:GUI="false"; docker compose up --build
```
With the Gazebo GUI, copy `.env.example` to `.env` (Docker Desktop on Windows with WSLg; on Linux set
`DISPLAY=:0`, `X11_SOCKET_DIR=/tmp/.X11-unix` and run `xhost +local:docker` once), then:
```bash
docker compose up --build
```
The mission logs `goal reached` or `goal FAILED` per leg:
```bash
docker logs -f warehouse_fleet_sim
```
Stop and remove the containers with `docker compose down`.

## Convert with doctor-ros
1. Install the `doctor-ros` Power in Kiro and open this repository.
2. Run the stages in order on the `warehouse_fleet` folder:
   `analyze` -> `migrate` -> `build` -> `verify` -> `fleet_config`
   (use `verify` with `record_baseline: true` the first time to record the ROS 1 baseline).
3. Results go to `migration/` on the new migration branch. Open `migration/report.html` to review them.

## More
The larger [hospital_fleets](../hospital_fleets/) demo and the full migration to ROS 2 Jazzy with
Open-RMF live on the `migration-demo` branch.
