#!/usr/bin/env bash
# Строим одну новую SLAM-карту и отдельно показываем две оценки локализации G1.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/g1/install/local_setup.bash
if [[ -n "${G1_LOCALIZATION_INSTALL:-}" ]]; then
    source "$G1_LOCALIZATION_INSTALL/local_setup.bash"
fi
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST PYTHONDONTWRITEBYTECODE=1

viewer=${G1_VIEWER_DIR:-/viewer}
mkdir -p "$viewer/runs" "$viewer/monitor" "${HOME:?}"
rm -f -- "$viewer/start.request" "$viewer/stop.request" "$viewer/shutdown.request" \
    "$viewer/current-run.txt" "$viewer/monitor/status.json" "$viewer/monitor/.status.next"
localizer=${G1_LOCALIZATION_INSTALL:-/opt/g1/install}/capstone_localization/lib/capstone_localization/localization_node
safety=/opt/g1/install/capstone_safety/lib/capstone_safety/safety_monitor_node
pids=()
drive_pid=''
current=''
started=0
cancelled=0
ready=0
performance_args_a=()
performance_args_b=()
if [[ -n "${G1_PERFORMANCE_DIR:-}" ]]; then
    mkdir -p "$G1_PERFORMANCE_DIR"
    performance_args_a=(-p "performance_output:=$G1_PERFORMANCE_DIR/A.csv")
    performance_args_b=(-p "performance_output:=$G1_PERFORMANCE_DIR/B.csv")
fi

state() {
    python3 - "$viewer" "$1" "${current#"$viewer"/}" "${2:-}" <<'PY'
import json
from pathlib import Path
import sys
import time
folder, phase, run, message = sys.argv[1:]
folder = Path(folder)
temporary = folder / '.session.next'
temporary.write_text(json.dumps({'state': phase, 'run_dir': run, 'message': message,
                                 'updated_wall_s': time.time()}) + '\n')
for _ in range(10):
    try:
        temporary.replace(folder / 'session.json')
        break
    except PermissionError:
        time.sleep(.01)
PY
}

cleanup() {
    local rc=$? pid attempt alive
    trap - EXIT
    if [[ -n "$drive_pid" ]]; then kill -TERM "$drive_pid" 2>/dev/null || true; fi
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    for ((attempt=0; attempt<40; ++attempt)); do
        alive=0
        for pid in "$drive_pid" "${pids[@]}"; do
            if [[ -n "$pid" ]] && kill -0 "$pid" 2>/dev/null; then alive=1; fi
        done
        if ((alive == 0)); then break; fi
        sleep .1
    done
    for pid in "$drive_pid" "${pids[@]}"; do
        if [[ -n "$pid" ]]; then
            kill -KILL "$pid" 2>/dev/null || true
            wait "$pid" 2>/dev/null || true
        fi
    done
    exit "$rc"
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM
state starting

bash /opt/capstone/start_simulator.sh > "$viewer/webots.log" 2>&1 &
simulator_pid=$!
pids+=("$simulator_pid")

# Оба фильтра получают обновляемую SLAM-карту. Только SLAM публикует map -> odom;
# узел B публикует odom -> base_link, а все преобразования A изолированы.
"$localizer" --ros-args -r __node:=g1_method_b -p use_sim_time:=true \
    -p method:=learned -p publish_map_tf:=false -p covariance_scale:=0.5277975060657475 \
    -p model_path:=/opt/g1/data/model.txt -r /map:=/mapping/map \
    "${performance_args_b[@]}" \
    > "$viewer/g1-b.log" 2>&1 &
pids+=("$!")
"$localizer" --ros-args -r __node:=g1_method_a -p use_sim_time:=true \
    -p method:=classical -p publish_map_tf:=false -p covariance_scale:=0.5277975060657475 \
    -r /map:=/mapping/map -r /localization/pose:=/g1/a/pose -r /state/odom:=/g1/a/odom \
    "${performance_args_a[@]}" \
    -r /diagnostics:=/g1/a/diagnostics -r /tf:=/g1/a/tf > "$viewer/g1-a.log" 2>&1 &
pids+=("$!")
"$safety" --ros-args -p use_sim_time:=true -p robot_radius:=0.272 -p margin:=0.35 \
    -p "v_max:=${G1_ROUTE_MAX_V:-0.15}" -p w_max:=0.35 \
    -p "rate_hz:=${G1_SAFETY_RATE_HZ:-20.0}" > "$viewer/safety.log" 2>&1 &
pids+=("$!")

if [[ -n "${G1_PERFORMANCE_DIR:-}" ]]; then
    observer="$(dirname -- "$localizer")/localization_runtime_observer"
    "$observer" --ros-args -r __node:=g1_runtime_observer_a -p use_sim_time:=true \
        -p pose_topic:=/g1/a/pose -p odom_topic:=/g1/a/odom \
        -p "performance_output:=$G1_PERFORMANCE_DIR/A-observer.csv" \
        > "$viewer/observer-a.log" 2>&1 &
    pids+=("$!")
    "$observer" --ros-args -r __node:=g1_runtime_observer_b -p use_sim_time:=true \
        -p "performance_output:=$G1_PERFORMANCE_DIR/B-observer.csv" \
        > "$viewer/observer-b.log" 2>&1 &
    pids+=("$!")
fi

slam_command=(ros2 run slam_toolbox async_slam_toolbox_node)
slam_environment=()
if [[ -n "${G1_LOOP_EVENT_HOOK:-}" ]]; then
    slam_environment=("G1_LOOP_HOOK_SO=$G1_LOOP_EVENT_HOOK"
                      "G1_LOOP_EVENT_CSV=$viewer/loop-closures.csv")
    slam_command=(bash /workspace/integration/g1_v1/mapping/slam_with_loop_events.sh
                  "${slam_command[@]}")
fi
env "${slam_environment[@]}" "${slam_command[@]}" --ros-args \
    --params-file "$viewer/slam.yaml" -r /map:=/mapping/map -r /map_metadata:=/mapping/map_metadata \
    -r /pose:=/mapping/pose > "$viewer/slam.log" 2>&1 &
pids+=("$!")
for ((attempt=0; attempt<30; ++attempt)); do
    if timeout 2s ros2 lifecycle get /slam_toolbox > "$viewer/slam-state.log" 2>&1; then break; fi
    sleep .2
done
timeout 10s ros2 lifecycle set /slam_toolbox configure >> "$viewer/slam-state.log" 2>&1
timeout 10s ros2 lifecycle set /slam_toolbox activate >> "$viewer/slam-state.log" 2>&1

(
    export G1_RUN_DIR="$viewer/monitor"
    while :; do
        python3 /opt/g1/observe.py >> "$viewer/monitor/observe.log" 2>&1 || true
        sleep .2
    done
) &
pids+=("$!")

while :; do
    if [[ -f "$viewer/shutdown.request" ]]; then state closed; exit 0; fi
    for pid in "${pids[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            if [[ "$pid" == "$simulator_pid" ]]; then state closed; exit 0; fi
            state failed 'A required process stopped; see the session logs'
            exit 1
        fi
    done
    if ((ready == 0)) && python3 - "$viewer/monitor/status.json" <<'PY'
import json
from pathlib import Path
import sys
try:
    value = json.loads(Path(sys.argv[1]).read_text())
    valid = all(row['pose'] is not None and row['accepted'] > 0
                for row in value['methods'].values())
except (OSError, ValueError, KeyError):
    valid = False
raise SystemExit(0 if valid else 1)
PY
    then ready=1; state ready; fi
    if [[ -f "$viewer/stop.request" ]]; then
        rm -f -- "$viewer/stop.request"
        if [[ -n "$drive_pid" ]]; then cancelled=1; kill -TERM "$drive_pid" 2>/dev/null || true; fi
    fi
    if [[ -f "$viewer/start.request" ]]; then
        rm -f -- "$viewer/start.request"
        if ((started == 0 && ready == 1)); then
            started=1
            current="$(mktemp -d "$viewer/runs/run.XXXXXXXX")"
            printf '%s\n' "${current#"$viewer"/}" > "$viewer/current-run.txt"
            state running
            G1_RUN_DIR="$current" timeout --signal=TERM --kill-after=4s "${G1_ROUTE_TIMEOUT:-7200}s" \
                python3 /workspace/integration/g1_v1/webots-demo/drive_route.py \
                "$viewer/route.json" --max-v "${G1_ROUTE_MAX_V:-0.15}" \
                --input-recovery-timeout "${G1_INPUT_RECOVERY_TIMEOUT:-10}" \
                --obstacle-recovery-timeout "${G1_OBSTACLE_RECOVERY_TIMEOUT:-2.0}" \
                --pose-source "${G1_ROUTE_POSE_SOURCE:-slam_tf}" \
                --control-wall-period "${G1_CONTROL_WALL_PERIOD:-0.048}" \
                > "$current/drive.log" 2>&1 &
            drive_pid=$!
        fi
    fi
    if [[ -n "$drive_pid" ]] && ! kill -0 "$drive_pid" 2>/dev/null; then
        if wait "$drive_pid"; then result=0; else result=$?; fi
        drive_pid=''
        printf '%s\n' "$result" > "$current/finished"
        # Сохраняем текущую карту занятости и граф независимо от успеха маршрута.
        graph_request=$(python3 -c 'import json,sys; print(json.dumps({"filename": sys.argv[1]}))' "$viewer/pose-graph")
        # Дочерний map_saver из Toolbox не наследует переназначение /map родительского процесса.
        # Явные пороги сохраняют значение PGM 205 как неизвестную клетку при повторной загрузке.
        timeout 20s ros2 run nav2_map_server map_saver_cli \
            -t /mapping/map -f "$viewer/slam-final" --fmt pgm --mode trinary \
            --free 0.196 --occ 0.65 --ros-args -p use_sim_time:=true \
            -p map_subscribe_transient_local:=true -p save_map_timeout:=10.0 \
            > "$viewer/save-map.log" 2>&1 || true
        timeout 20s ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
            "$graph_request" > "$viewer/save-graph.log" 2>&1 || true
        if ((cancelled)); then state stopped 'Route stopped';
        elif ((result == 0)); then state complete;
        else state failed 'Route stopped; see the run log'; fi
    fi
    sleep .15
done
