#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."
layout=${LAYOUT:-test_0}
manual=${MAPPING_CONTROL:-auto}
[[ "$layout" == test_0 || "$layout" == test_1 ]] || exit 2
mkdir -p results
out=$(mktemp -d "$PWD/results/slam-${layout}.XXXXXX")
project="capstone-slam-s1-$$"
export CAPSTONE_MAPPING_WORLD="s1_$layout.wbt"
cat > "$out/mapping.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      SIM_WORLD: "${CAPSTONE_MAPPING_WORLD:?}"
  dev:
    image: capstone-slam-demo:local
YAML
compose=(docker compose -p "$project" "$@" -f "$out/mapping.compose.yml" --profile gui)
viewer="${project}-rviz"
mapping="${project}-mapping"
controls="${project}-controls"
cleanup() {
  docker rm -f "$controls" >/dev/null 2>&1 || true
  docker stop -t 8 "$mapping" >/dev/null 2>&1 || true
  docker logs "$viewer" > "$out/rviz.log" 2>&1 || true
  docker rm -f "$viewer" >/dev/null 2>&1 || true
  "${compose[@]}" logs --no-color simulator > "$out/simulator.log" || true
  "${compose[@]}" down --remove-orphans >/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

echo "Карта и журналы: $out"
"${compose[@]}" up -d --no-build simulator
"${compose[@]}" run -d --no-deps --name "$viewer" gui \
  rviz2 -d /workspace/rviz/s1_mapping.rviz --ros-args -p use_sim_time:=true
if [[ "$manual" == manual ]]; then
  "${compose[@]}" run -d --no-deps --name "$controls" gui \
    python3 -u /workspace/scripts/s1_mapping_teleop.py "$layout" "/workspace/results/${out##*/}"
fi
# Expand process IDs and mapping parameters inside the dev container.
# shellcheck disable=SC2016
"${compose[@]}" run --rm --no-deps --name "$mapping" \
  -e "LAYOUT=$layout" -e "MAPPING_CONTROL=$manual" -v "$out:/mapping" dev bash -c '
    set -eo pipefail
    source /workspace/ros2_ws/install/setup.bash
    timeout 90s ros2 topic echo --once /clock rosgraph_msgs/msg/Clock --qos-reliability best_effort >/dev/null
    ros2 run capstone_localization localization_node --ros-args -p use_sim_time:=true -p publish_map_tf:=false > /mapping/odometry.log 2>&1 &
    localization=$!
    ros2 launch capstone_safety safety.launch.py > /mapping/safety.log 2>&1 &
    safety=$!
    ros2 launch slam_toolbox online_async_launch.py \
      slam_params_file:=/workspace/ml/localization/slam_humble.yaml > /mapping/slam.log 2>&1 &
    slam=$!
    trap "kill -TERM $localization $safety $slam 2>/dev/null || true; wait || true" EXIT
    if [[ "$MAPPING_CONTROL" == manual ]]; then
      echo "Ручное управление открыто в отдельном окне."
      wait "$slam"
    else
      python3 -u /workspace/scripts/drive_s1_mapping.py "$LAYOUT" /mapping
    fi
  ' 2>&1 | tee "$out/drive.log"
