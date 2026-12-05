#!/usr/bin/env bash
# Сохраняем явно переназначенный топик SLAM; не запускаем симулятор и не создаём команды движения.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
prefix=${1:-/viewer/slam-final}
topic=${2:-/mapping/map}
exec ros2 run nav2_map_server map_saver_cli -t "$topic" -f "$prefix" \
  --fmt pgm --mode trinary --free 0.196 --occ 0.65 --ros-args \
  -p use_sim_time:=true -p map_subscribe_transient_local:=true \
  -p save_map_timeout:=10.0
