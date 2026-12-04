#!/usr/bin/env bash
# Render the Doctor ROS dashboard for hospital_fleets as static HTML.
#
# The dashboard is a read-only, server-rendered site that binds to 127.0.0.1,
# so CI starts it, mirrors every page with wget, and publishes the result.
#
# Usage: snapshot-dashboard.sh <output-dir>
# Env:   MIGRATION_BRANCH  branch holding migration/report.html (default: current branch)
#        DASHBOARD_PORT    local port for the temporary server (default: 8765;
#                          the port after it is also used briefly)
set -euo pipefail

out="${1:?usage: snapshot-dashboard.sh <output-dir>}"
port="${DASHBOARD_PORT:-8765}"
fleet="hospital_fleets"
branch="${MIGRATION_BRANCH:-$(git rev-parse --abbrev-ref HEAD)}"
base=""
pid=""
# Usage: start_dashboard <port>. Each run uses its own port because the
# dashboard refuses a port that is still in TIME_WAIT after the last run.
start_dashboard() {
  base="http://127.0.0.1:$1"
  # Pin Python so uv does not pick a release without prebuilt wheels for the
  # dashboard's dependencies (zstandard, lz4). setsid gives the server its own
  # process group, so stop_dashboard stops uvx and its Python child together.
  setsid uvx --python 3.12 --from doctor-ros-mcp==2.0.0 \
    doctor-ros start -r "$fleet" --port "$1" >/tmp/doctor-ros-dashboard.log 2>&1 &
  pid=$!
  for _ in $(seq 1 180); do
    curl -fsS "$base/" >/dev/null 2>&1 && return 0
    kill -0 "$pid" 2>/dev/null || break
    sleep 1
  done
  echo "Dashboard did not start:" >&2
  cat /tmp/doctor-ros-dashboard.log >&2
  exit 1
}
stop_dashboard() {
  if [ -z "$pid" ]; then return 0; fi
  kill -- "-$pid" 2>/dev/null || kill "$pid" 2>/dev/null || true
  wait "$pid" 2>/dev/null || true
  pid=""
  for _ in $(seq 1 30); do
    curl -fsS "$base/" >/dev/null 2>&1 || return 0
    sleep 1
  done
  echo "Dashboard at $base did not stop" >&2
  exit 1
}
trap stop_dashboard EXIT

# The dashboard keeps per-fleet state under .git/doctor-ros, which a fresh
# checkout does not have. Ask the dashboard where it expects credits.yaml,
# then seed that folder from the committed copy.
start_dashboard "$((port + 1))"
fleet_url="$(curl -fsS "$base/" | grep -o '/fleet/[0-9a-f]*' | head -n1 || true)"
credits_path="$(curl -fsS "$base$fleet_url" | grep -o '[^>]*doctor-ros/fleets/[^<]*/credits\.yaml' | head -n1 || true)"
stop_dashboard
if [ -z "$credits_path" ]; then
  echo "Could not find the dashboard state folder for $fleet" >&2
  exit 1
fi

state_dir="$(dirname "$credits_path")"
mkdir -p "$state_dir"
cp "$fleet/migration/credits.yaml" "$state_dir/credits.yaml"
cat >"$state_dir/state.yaml" <<EOF
schema_version: 1
source_branch: main
migration_branch: ${branch}
clean_working_tree: true
setup_outcome: success
fleet_prefix: ${fleet}
subfolder_confirmed: true
EOF

start_dashboard "$port"

# Mirror the site. --convert-links rewrites the dashboard's root-relative
# links (/web/app.css, /fleet/...) to relative ones, so the snapshot works
# under any URL prefix, such as a GitHub Pages project site.
tmp="$(mktemp -d)"
wget --quiet --recursive --level=inf --page-requisites --convert-links \
  --adjust-extension --no-host-directories --directory-prefix="$tmp" "$base/" || true

stop_dashboard

if ! grep -q 'migration report' "$tmp${fleet_url}/file/report.html" 2>/dev/null; then
  echo "Snapshot is missing the migration report; got:" >&2
  find "$tmp" -type f >&2
  exit 1
fi

mkdir -p "$out"
cp -R "$tmp"/. "$out"/
echo "Dashboard snapshot written to $out"
find "$out" -type f | sort
