#!/usr/bin/env bash
# Open-RMF corridor demo for hospital_fleets (migration-demo branch, Mac side).
# Run from example-fleets/hospital_fleets on the Mac host, with the stack already up.
#
#   ./rmf_corridor_demo.sh              check localization, send both robots home, then run the corridor conflict
#   ./rmf_corridor_demo.sh --reset-pose also set both AMCL poses to the spawn poses first (only if robots are at spawn)
#   ./rmf_corridor_demo.sh home         only send both robots home (between takes)
set -euo pipefail

export WINDOWS_IP="${WINDOWS_IP:-172.20.10.3}"
DC="docker-compose -f docker-compose.yaml -f migration/fleet/rmf/docker-compose.rmf.yml -f compose.mac.yaml"

ROS_SVC=linen-bot             # any container with ros2 on the graph
RMF_SVC=rmf-fleet-manager     # has /rmf/dispatch.py
ADAPTER_SVC=rmf-fleet-adapter
WATCH_SVC=corridor-watch

# name  spawn_x spawn_y spawn_yaw  home_waypoint
ROBOTS=(
  "linen_bot -5.0 -17.5 0.0 linen_home"
  "meal_bot 5.0 -9.0 -1.5708 meal_home"
)
CONFLICT="linen_bot=east_bay meal_bot=west_bay"
HOME_TOLERANCE=0.6   # metres
HOME_TIMEOUT=180     # seconds

ros() {  # ros <service> <command>
  $DC exec -T "$1" bash -c "source /opt/ros/jazzy/setup.bash && $2"
}

pose_of() {  # prints "x y" from AMCL, or nothing
  ros "$ROS_SVC" "ros2 topic echo /$1/amcl_pose --once --qos-durability transient_local --field pose.pose.position" 2>/dev/null \
    | awk '/^x:/{x=$2} /^y:/{y=$2} END{if (x != "") printf "%.2f %.2f\n", x, y}'
}

set_pose() {  # set_pose <robot> <x> <y> <yaw>
  ros "$ROS_SVC" "python3 - $1 $2 $3 $4 <<'EOF'
import math, subprocess, sys
r, x, y, yaw = sys.argv[1], *map(float, sys.argv[2:5])
cov = [0.0]*36; cov[0] = cov[7] = 0.25; cov[35] = 0.07
msg = ('{header: {frame_id: map}, pose: {pose: {position: {x: %f, y: %f}, orientation: {z: %f, w: %f}}, covariance: %s}}'
       % (x, y, math.sin(yaw/2), math.cos(yaw/2), cov))
subprocess.run(['ros2', 'topic', 'pub', '--once', f'/{r}/initialpose',
                'geometry_msgs/msg/PoseWithCovarianceStamped', msg], check=True, stdout=subprocess.DEVNULL)
EOF"
}

dispatch() {  # dispatch "robot=waypoint ..."
  echo ">> dispatch.py $1"
  ros "$RMF_SVC" "python3 /rmf/dispatch.py $1"
}

wait_home() {
  local start=$SECONDS
  for entry in "${ROBOTS[@]}"; do
    read -r name _ _ _ home <<<"$entry"
    local hx hy
    read -r hx hy < <(awk -v n="$home" '$1 == n {print $2, $3}' <<<"linen_home -5.0 -17.5
meal_home 5.0 -9.0")
    printf ">> waiting for %s at %s" "$name" "$home"
    while true; do
      local p; p=$(pose_of "$name")
      if [[ -n "$p" ]] && awk -v p="$p" -v hx="$hx" -v hy="$hy" -v t="$HOME_TOLERANCE" \
           'BEGIN{split(p, a, " "); exit !(sqrt((a[1]-hx)^2 + (a[2]-hy)^2) < t)}'; then
        echo " ... there ($p)"; break
      fi
      if (( SECONDS - start > HOME_TIMEOUT )); then
        echo; echo "!! $name not home after ${HOME_TIMEOUT}s (last pose: ${p:-none}). Check the adapter log."; exit 1
      fi
      printf "."; sleep 3
    done
  done
}

# --- send-home-only mode -------------------------------------------------------------------
if [[ "${1:-}" == "home" ]]; then
  dispatch "linen_bot=linen_home meal_bot=meal_home"
  wait_home
  exit 0
fi

# --- 1. bays loaded? -----------------------------------------------------------------------
echo "== 1. checking the nav graph has east_bay and west_bay"
if ! $DC exec -T "$ADAPTER_SVC" bash -c 'grep -q east_bay /rmf/nav_graphs/*.yaml && grep -q west_bay /rmf/nav_graphs/*.yaml'; then
  echo "!! bays missing from /rmf/nav_graphs. Pull the migration-demo fix, then restart $ADAPTER_SVC."; exit 1
fi

# --- 2. localization -----------------------------------------------------------------------
echo "== 2. localization"
if [[ "${1:-}" == "--reset-pose" ]]; then
  for entry in "${ROBOTS[@]}"; do
    read -r name x y yaw _ <<<"$entry"
    echo ">> setting $name initial pose to spawn ($x, $y, $yaw)"
    set_pose "$name" "$x" "$y" "$yaw"
  done
  sleep 3
fi
for entry in "${ROBOTS[@]}"; do
  read -r name _ <<<"$entry"
  p=$(pose_of "$name")
  if [[ -z "$p" ]]; then
    echo "!! no AMCL pose for $name. If it is at its spawn, rerun with --reset-pose."; exit 1
  fi
  echo "   $name at $p"
done

# --- 3. both robots home -------------------------------------------------------------------
echo "== 3. sending both robots home"
dispatch "linen_bot=linen_home meal_bot=meal_home"
wait_home

# --- 4. fresh counters ---------------------------------------------------------------------
echo "== 4. restarting $WATCH_SVC so its counters start at zero"
$DC restart "$WATCH_SVC" >/dev/null
sleep 8

# --- 5. the conflict -----------------------------------------------------------------------
echo
read -r -p "== 5. Start recording on the Windows Gazebo window, then press Enter to send the corridor conflict "
dispatch "$CONFLICT"

echo "== following the adapter (Ctrl-C to stop; both robots should reach their bays, one waiting for the other)"
$DC logs -f --no-log-prefix --since 5s "$ADAPTER_SVC" $WATCH_SVC 2>/dev/null \
  | grep --line-buffered -E "Planning for \[fleet|Executing go_to_place|Commanding|negotiat|SUMMARY|DEADLOCK|COLLISION|ABORTED"