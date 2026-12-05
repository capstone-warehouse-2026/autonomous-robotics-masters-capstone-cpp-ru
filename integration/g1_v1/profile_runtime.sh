#!/usr/bin/env bash
# Измеряем работу настоящих ROS-узлов на синтетических входах, без Webots и GT.
set -eo pipefail
if (( $# < 2 || $# > 3 )); then
  echo "Usage: $0 NEW_OUTPUT_DIR FROZEN_MODEL [WALL_SECONDS]" >&2
  exit 2
fi
here="$(cd -- "$(dirname -- "$0")" && pwd)"
output="$1"
model="$(realpath -e "$2")"
seconds="${3:-30}"
if [[ ! "$seconds" =~ ^[1-9][0-9]*$ ]] || ((seconds > 300)); then
  echo 'WALL_SECONDS must be an integer in 1..300' >&2
  exit 2
fi
if [[ -e "$output" ]]; then echo 'Use a fresh output directory' >&2; exit 2; fi
mkdir -p -- "$output"
output="$(realpath -e "$output")"
source /opt/ros/jazzy/setup.bash
overlay="${G1_INSTALL_PREFIX:-$here/../../ros2_ws/install}"
source "$overlay/local_setup.bash"
prefix="$(ros2 pkg prefix capstone_localization)/lib/capstone_localization"
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST ROS_DOMAIN_ID="${G1_TIMING_DOMAIN_ID:-199}"
export ROS_LOG_DIR="$output/ros-log" PYTHONDONTWRITEBYTECODE=1
pids=()
cleanup() {
  local pid
  trap - EXIT
  for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
  for pid in "${pids[@]}"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

"$prefix/localization_node" --ros-args -r __node:=g1_timing_a \
  -p use_sim_time:=true -p method:=classical -p "performance_output:=$output/A.csv" \
  -r /localization/pose:=/g1/a/pose -r /state/odom:=/g1/a/odom \
  -r /diagnostics:=/g1/a/diagnostics -r /tf:=/g1/a/tf > "$output/A.log" 2>&1 &
pids+=("$!")
"$prefix/localization_node" --ros-args -r __node:=g1_timing_b \
  -p use_sim_time:=true -p method:=learned -p "model_path:=$model" \
  -p "performance_output:=$output/B.csv" > "$output/B.log" 2>&1 &
pids+=("$!")
"$prefix/localization_runtime_observer" --ros-args -r __node:=g1_timing_observer_a \
  -p use_sim_time:=true -p pose_topic:=/g1/a/pose -p odom_topic:=/g1/a/odom \
  -p "performance_output:=$output/A-observer.csv" > "$output/A-observer.log" 2>&1 &
pids+=("$!")
"$prefix/localization_runtime_observer" --ros-args -r __node:=g1_timing_observer_b \
  -p use_sim_time:=true -p "performance_output:=$output/B-observer.csv" \
  > "$output/B-observer.log" 2>&1 &
pids+=("$!")
python3 "$here/fixture.py" sensors > "$output/fixture.log" 2>&1 &
pids+=("$!")
sleep "$seconds"
for pid in "${pids[@]}"; do
  if ! kill -0 "$pid" 2>/dev/null; then echo 'A profiling process exited early' >&2; exit 1; fi
done
# Linux напрямую сообщает максимальный объём резидентной памяти каждого живого узла.
# Сохраняем исходное состояние процесса: VmHWM относится ко всей памяти узла, а не к весам MLP
# или отдельному выделению памяти для вывода модели. Снимаем данные до штатного завершения.
for index in 0 1; do
  method=A
  if ((index == 1)); then method=B; fi
  cat "/proc/${pids[$index]}/status" > "$output/$method-process-status.txt"
done
cleanup
for method in A B; do
  "$prefix/localization_runtime_metrics" "$output/$method.csv" \
    "$output/$method-observer.csv" > "$output/$method.json"
done
echo "PASS G1 ROS runtime profile: $output"
