#!/usr/bin/env bash
# Run inside the GUI container. Refresh the frozen map once RViz subscribes.
set -euo pipefail

refresh_map() {
  local info prefix attempt
  for ((attempt=0; attempt<15; ++attempt)); do
    info="$(timeout 4 ros2 topic info /map --verbose 2>/dev/null || true)"
    if [[ "$info" == *'Node name: rviz'* && "$info" == *'Node name: map_server'* ]]; then
      prefix="$(ros2 pkg prefix --share capstone_localization)" || return
      timeout 10 ros2 service call /map_server/load_map nav2_msgs/srv/LoadMap \
        "{map_url: '$prefix/maps/warehouse-map.yaml'}" >/dev/null
      return
    fi
    sleep 1
  done
}

refresh_map &
refresh_pid=$!
trap 'kill "$refresh_pid" 2>/dev/null || true' EXIT
rviz2 -d /workspace/rviz/capstone.rviz
