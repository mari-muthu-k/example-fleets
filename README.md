# Example fleets

Each sub-folder is one self-contained ROS 1 fleet: its own Docker image, ROS master, simulator,
robots and catkin package. Fleets share nothing, so you can run one, or several at once.
There are two fleets today. Start with [warehouse_fleet/](warehouse_fleet/), the quick-start fleet.

| Fleet | Folder | What it is |
|---|---|---|
| Warehouse fleet (quick start) | [warehouse_fleet/](warehouse_fleet/) | 2 small robots (picker, packer) sharing one doorway in a 10 x 6 m room, built to try `doctor-ros` in a few minutes |
| Hospital corridor fleet | [hospital_fleets/](hospital_fleets/) | 2 service robots (linen, meal) sharing one narrow corridor in the AWS RoboMaker hospital world (Gazebo + move_base), set up so a corridor deadlock can be watched and measured |

## Running a fleet

```bash
cd <fleet_folder>
docker compose up --build      # first run builds the image
docker compose down            # stop and remove this fleet's containers
```

## Layout of a fleet

```
<fleet_folder>/
├── docker-compose.yaml   # `name: <fleet_folder>` at the top
├── Dockerfile            # image tagged <fleet_folder>:<ros_distro>
├── .env                  # display / host settings for this fleet
├── README.md
└── src/<package>/        # catkin package(s), copied into the image and bind-mounted
```

## Rules for adding a new fleet

Following these keeps fleets from clashing when several run at the same time:

1. **One folder per fleet.** Never put a `docker-compose.yaml`, `Dockerfile`, `.env` or
   `src/` directly in `examples/`.
2. **Set a unique project name** with `name: <fleet_folder>` at the top of the compose file.
   This gives each fleet its own Docker network, and with it its own ROS master.
3. **Use a unique image tag** (`image: <fleet_folder>:<distro>`), or fleets will overwrite
   each other's builds.
4. **Prefix every `container_name`** with the fleet (e.g. `hospital_ros_master`), or leave
   it out and let compose name the containers.
5. **Don't publish host ports** (e.g. `11311:11311`) unless you need them. If you do, give
   each fleet different ones.
6. **Use unique catkin package names** across fleets so `roslaunch <pkg>` is never ambiguous.
