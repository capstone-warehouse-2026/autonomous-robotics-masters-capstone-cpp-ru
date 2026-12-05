#!/usr/bin/env bash
# Поддерживаем сеанс просмотра G1 A/B; движение начинается только по запросу из окна просмотра.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
source /opt/g1/install/local_setup.bash
unset ROS_LOCALHOST_ONLY ROS_STATIC_PEERS
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST

viewer=${G1_VIEWER_DIR:-/viewer}
mkdir -p "$viewer/runs" "$viewer/monitor" "${HOME:?}"
rm -f -- "$viewer/start.request" "$viewer/stop.request" "$viewer/shutdown.request" "$viewer/current-run.txt" \
    "$viewer/monitor/status.json" "$viewer/monitor/.status.next"
localizer=/opt/g1/install/capstone_localization/lib/capstone_localization/localization_node
safety=/opt/g1/install/capstone_safety/lib/capstone_safety/safety_monitor_node
covariance_scale="$(python3 -c 'import json; print(json.load(open("/opt/g1/data/route.json"))["classical_scale"])')"
route_file=${G1_ROUTE_FILE:-}
pids=()
drive_pid=''
current=''
started=0
cancelled=0
ready=0

state() {
    python3 - "$viewer" "$1" "${current#"$viewer"/}" "${2:-}" <<'PY'
import json
from pathlib import Path
import sys
import time
folder, phase, run, message = sys.argv[1:]
folder = Path(folder)
out = folder / '.session.next'
out.write_text(json.dumps({'state': phase.lower(), 'run_dir': run, 'message': message,
                           'updated_wall_s': time.time()}) + '\n')
out.replace(folder / 'session.json')
PY
}

cleanup() {
    local rc=$? pid attempt
    trap - EXIT
    if [[ -n "$drive_pid" ]]; then kill -TERM "$drive_pid" 2>/dev/null || true; fi
    for pid in "${pids[@]}"; do kill -TERM "$pid" 2>/dev/null || true; done
    # ROS launch передаёт TERM процессам Webots и контроллера. Ограничиваем время завершения,
    # чтобы закрытие окна не оставляло сеанс в бесконечном ожидании дочернего процесса.
    for ((attempt=0; attempt<40; ++attempt)); do
        local alive=0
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
state Starting

bash /opt/capstone/start_simulator.sh > "$viewer/webots.log" 2>&1 &
pids+=("$!")
simulator_pid=$!
"$localizer" --ros-args -r __node:=g1_method_b -p use_sim_time:=true -p method:=learned \
    -p "covariance_scale:=$covariance_scale" -p model_path:=/opt/g1/data/model.txt \
    > "$viewer/g1-b.log" 2>&1 &
pids+=("$!")
"$localizer" --ros-args -r __node:=g1_method_a -p use_sim_time:=true -p method:=classical \
    -p "covariance_scale:=$covariance_scale" \
    -r /localization/pose:=/g1/a/pose -r /state/odom:=/g1/a/odom \
    -r /diagnostics:=/g1/a/diagnostics -r /tf:=/g1/a/tf \
    > "$viewer/g1-a.log" 2>&1 &
pids+=("$!")
python3 /opt/g1/map.py > "$viewer/map.log" 2>&1 &
pids+=("$!")
"$safety" --ros-args -p use_sim_time:=true -p robot_radius:=0.272 -p margin:=0.35 \
    -p v_max:=0.15 -p w_max:=0.35 > "$viewer/safety.log" 2>&1 &
pids+=("$!")

# Существующий оценщик только читает данные. Выделяем ему отдельный каталог без
# отметки завершения, чтобы панель продолжала получать позы после остановки маршрута.
(
    export G1_RUN_DIR="$viewer/monitor"
    while :; do
        python3 /opt/g1/observe.py >> "$viewer/monitor/observe.log" 2>&1 || true
        sleep .2
    done
) &
pids+=("$!")

while :; do
    if [[ -f "$viewer/shutdown.request" ]]; then
        rm -f -- "$viewer/shutdown.request"
        state Closed
        exit 0
    fi
    for pid in "${pids[@]}"; do
        if ! kill -0 "$pid" 2>/dev/null; then
            if [[ "$pid" == "$simulator_pid" ]]; then
                state Stopped 'Webots closed'
                exit 0
            fi
            state Failed 'A required process stopped; see the session logs'
            exit 1
        fi
    done
    if ((ready == 0)) && python3 - "$viewer/monitor/status.json" <<'PY'
import json
from pathlib import Path
import sys
try:
    result = json.loads(Path(sys.argv[1]).read_text())
    valid = all(row['pose'] is not None and row['accepted'] > 0
                for row in result['methods'].values())
except (OSError, ValueError, KeyError):
    valid = False
raise SystemExit(0 if valid else 1)
PY
    then
        ready=1
        state Ready
    fi
    if [[ -f "$viewer/stop.request" ]]; then
        rm -f -- "$viewer/stop.request"
        if [[ -n "$drive_pid" ]]; then
            cancelled=1
            kill -TERM "$drive_pid" 2>/dev/null || true
        fi
    fi
    if [[ -f "$viewer/start.request" ]]; then
        rm -f -- "$viewer/start.request"
        if ((started == 0 && ready == 1)); then
            started=1
            current="$(mktemp -d "$viewer/runs/run.XXXXXXXX")"
            printf '%s\n' "${current#"$viewer"/}" > "$viewer/.current-run.next"
            mv "$viewer/.current-run.next" "$viewer/current-run.txt"
            state Running
            if [[ -n "$route_file" ]]; then
                G1_RUN_DIR="$current" timeout --signal=TERM --kill-after=4s \
                    "${G1_ROUTE_WALL_LIMIT_S:-1800}s" \
                    python3 /workspace/integration/g1_v1/webots-demo/drive_route.py \
                    "$route_file" --max-v .15 > "$current/drive.log" 2>&1 &
            else
                G1_RUN_DIR="$current" timeout --signal=TERM --kill-after=4s 82s \
                    python3 /opt/g1/drive.py > "$current/drive.log" 2>&1 &
            fi
            drive_pid=$!
        fi
    fi
    if [[ -n "$drive_pid" ]] && ! kill -0 "$drive_pid" 2>/dev/null; then
        if wait "$drive_pid"; then result=0; else result=$?; fi
        drive_pid=''
        printf '%s\n' "$result" > "$current/finished"
        if ((cancelled)); then
            state Stopped 'Route stopped'
        elif ((result == 0)); then
            state Complete
        else
            state Failed 'Route did not complete; see the run log'
        fi
    fi
    sleep .15
done
