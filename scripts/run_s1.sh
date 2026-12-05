#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

scenario=${SCENARIO:-S1}
scene=${SCENE:-}
episode=${EPISODE:-}
if [[ "$scenario" == S2 ]]; then
  if [[ -z "$scene" ]]; then
    scene=2
    if [[ "$episode" == s2-original-* ]]; then scene=1; fi
  fi
  case "$scene" in
    1) episode=${episode:-s2-original-01} ;;
    2) episode=${episode:-s2-test_0-dev} ;;
    *) echo "SCENE должен быть 1 или 2." >&2; exit 2 ;;
  esac
  if [[ "$scene" == 1 && ! "$episode" =~ ^s2-original-(0[1-9]|10)$ ||
        "$scene" == 2 && "$episode" != s2-test_0-dev && ! "$episode" =~ ^s2-test_0-(0[1-9]|10)$ ]]; then
    echo "Эпизод $episode не относится к сцене $scene." >&2
    exit 2
  fi
elif [[ "$scenario" == S3 || "$scenario" == S4 ]]; then
  family=${scenario,,}
  if [[ -z "$scene" ]]; then
    scene=2
    if [[ "$episode" == "$family"-original-* ]]; then scene=1; fi
  fi
  case "$scene" in
    1) episode=${episode:-$family-original-01} ;;
    2) episode=${episode:-$family-test_0-01} ;;
    *) echo "SCENE должен быть 1 или 2." >&2; exit 2 ;;
  esac
  if [[ "$scene" == 1 && ! "$episode" =~ ^$family-original-(0[1-9]|10)$ ||
        "$scene" == 2 && ! "$episode" =~ ^$family-test_0-(0[1-9]|10)$ ]]; then
    echo "Эпизод $episode не относится к сцене $scene." >&2
    exit 2
  fi
elif [[ "$scenario" == S1 ]]; then
  if [[ -z "$scene" ]]; then
    scene=1
    if [[ "$episode" == s1-test_0-* ]]; then scene=2; fi
  fi
  case "$scene" in
    1) episode=${episode:-s1-original-01} ;;
    2) episode=${episode:-s1-test_0-01} ;;
    *) echo "SCENE должен быть 1 (исходный склад) или 2 (отредактированный склад)." >&2; exit 2 ;;
  esac
  if [[ "$scene" == 1 && "$episode" != s1-dev && "$episode" != s1-demo && ! "$episode" =~ ^s1-original-(0[1-9]|10)$ ||
        "$scene" == 2 && ! "$episode" =~ ^s1-test_0-(0[1-9]|10)$ ]]; then
    echo "Эпизод $episode не относится к сцене $scene." >&2
    exit 2
  fi
else
  echo "Неизвестный сценарий: $scenario" >&2
  exit 2
fi

ppo_recovery=${PPO_RECOVERY:-0}
case "$ppo_recovery" in
  0) recovery_arg=false ;; 1) recovery_arg=true ;;
  *) echo "PPO_RECOVERY должен быть 0 или 1." >&2; exit 2 ;;
esac
profile=${CONFIG:-C0}
case "$profile" in C0|C1|C2|C3|C4|C5|C6) ;; *) echo "Неизвестный профиль: $profile" >&2; exit 2;; esac
# RVIZ=0: graphical run without the RViz window. It only displays topics but takes
# about as much CPU as Webots on a laptop, slowing the simulation.
rviz=${RVIZ:-1}
case "$rviz" in 0|1) ;; *) echo "RVIZ должен быть 0 или 1." >&2; exit 2;; esac
# OVERLAY=0: no per-group status lines over the Webots view (graphical runs only).
overlay=${OVERLAY:-1}
case "$overlay" in 0|1) ;; *) echo "OVERLAY должен быть 0 или 1." >&2; exit 2;; esac
model=
if [[ "$profile" == C1 || "$profile" == C6 ]]; then
  if [[ -z "${G1_MODEL:-}" || ! -f "$G1_MODEL" || ! -r "$G1_MODEL" ]]; then
    echo "Для $profile укажите файл замороженной модели G1: G1_MODEL=/путь/к/модели." >&2
    exit 2
  fi
  model=$(realpath -- "$G1_MODEL")
  python3 - "$model" <<'PYTHON'
import math
import sys
from pathlib import Path

try:
    tag, *weights = Path(sys.argv[1]).read_text(encoding="utf-8").split()
    if tag != "G1_MLP_V1" or len(weights) != 91 or not all(map(math.isfinite, map(float, weights))):
        raise ValueError
except (OSError, ValueError):
    raise SystemExit("G1_MODEL: ожидается распакованный model.txt формата G1_MLP_V1.")
PYTHON
fi
if [[ ! -f ros2_ws/install/setup.bash ||
      ! -x ros2_ws/build/capstone_mission/mission_node ]]; then
  echo "Сначала выполните make build." >&2
  exit 1
fi
if [[ ${1:-} == --check ]]; then
  exit 0
fi
project="capstone-s1-$$"
mkdir -p results
HOST_UID=$(id -u)
HOST_GID=$(id -g)
export HOST_UID HOST_GID
if [[ -n "${S1_RUN_DIR:-}" ]]; then
  out=$(realpath -m -- "$S1_RUN_DIR")
  mkdir -- "$out"
else
  out=$(mktemp -d "$PWD/results/${episode}.XXXXXX")
fi
compose=(docker compose -p "$project")
gui=false
if [[ ${1:-} == --gui ]]; then
  shift
  gui=true
  compose+=("$@" --profile gui)
fi
if ! "$gui"; then
  overlay=0
fi
viewer="${project}-rviz"
autonomy="${project}-autonomy"
manifest=/workspace/ros2_ws/src/capstone_bringup/scenarios/s1-dev.yaml
map=/workspace/ros2_ws/src/capstone_localization/maps/warehouse-map.yaml
model_args=()
if [[ -n "$model" ]]; then
  model_args=(-v "$model:/episode-g1-model:ro" -e S1_MODEL=/episode-g1-model)
fi
if [[ "$episode" != s1-dev ]]; then
  if [[ "$scenario" != S1 ]]; then
    family=${scenario,,}
    layout="${episode#"$family"-}"
    layout="${layout%-*}"
    manifest="/workspace/ros2_ws/src/capstone_bringup/scenarios/$family/$episode.json"
  else
    if [[ "$episode" == s1-demo ]]; then
      layout=original
    else
      layout="${episode#s1-}"
      layout="${layout%-*}"
    fi
    manifest="/workspace/ros2_ws/src/capstone_bringup/scenarios/s1/$episode.json"
  fi

  selection=$(python3 - "$manifest" "$layout" "$out" "$overlay" <<'PYTHON'
import hashlib
import json
import re
import sys
from pathlib import Path

manifest, layout, output, overlay = sys.argv[1:]
source = Path(manifest.removeprefix("/workspace/"))
output = Path(output)
catalog = json.loads((source.parent.parent / "s1/catalog.json").read_text(encoding="utf-8"))
entry = catalog[layout]
episode = json.loads(source.read_text(encoding="utf-8"))
world = Path(entry["world"])
map_yaml = Path(entry["map"])
map_data = map_yaml.with_suffix(".pgm")
expected = {
    world: entry["world_sha256"], map_yaml: entry["map_sha256"],
    map_data: entry["occupancy_sha256"],
}
if episode["split"] == "test" and episode["episode_id"].startswith("s1-"):
    expected[source] = next(row["sha256"] for row in entry["episodes"] if row["path"] == str(source))
elif episode["split"] == "test":
    family = json.loads((source.parent / "catalog.json").read_text(encoding="utf-8"))
    expected[source] = next(row["sha256"] for row in family[layout] if row["path"] == str(source))
for path, digest in expected.items():
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise SystemExit(f"Scenario artifact SHA-256 mismatch: {path}")
text, replacements = re.subn(r"(?m)^(  randomSeed )[+-]?\d+\s*$",
                             lambda match: f"{match[1]}{episode['seed']}",
                             world.read_text(encoding="utf-8"))
if replacements == 0:
    # Webots omits default fields when saving a world from the editor.
    text, replacements = re.subn(
        r"(?m)^WorldInfo \{$",
        lambda match: f"{match[0]}\n  randomSeed {episode['seed']}", text,
    )
if replacements != 1:
    raise SystemExit("Expected exactly one Webots randomSeed or WorldInfo")
if "crossing" in episode:
    sys.path.insert(0, "scripts")
    from s2_world import add_crossing

    text = add_crossing(text, episode, entry["spawn_world_xy_yaw"])
if "blockage" in episode:
    sys.path.insert(0, "scripts")
    from s3_world import add_blockage

    text = add_blockage(text, episode, entry["spawn_world_xy_yaw"])
if overlay == "1":
    sys.path.insert(0, "scripts")
    from overlay_world import add_overlay

    text = add_overlay(text)
(output / "world.wbt").write_text(text, encoding="utf-8")
(output / "manifest.json").write_bytes(source.read_bytes())
# S3/S4: the robot receives only stations and jobs; barrier and disturbance stay in the simulator.
mission = {key: value for key, value in episode.items() if key not in ("blockage", "disturbance")}
(output / "mission.json").write_text(json.dumps(mission, ensure_ascii=False, indent=2) + "\n",
                                     encoding="utf-8")
disturbance = episode.get("disturbance", {})
motion = depth = ""
if disturbance.get("type") == "motion":
    motion = " ".join(str(disturbance[k]) for k in ("start_sim_s", "end_sim_s", "left_ratio", "right_ratio"))
elif disturbance.get("type") == "depth":
    depth = " ".join(str(disturbance[k]) for k in (
        "start_sim_s", "end_sim_s", "sigma0_m", "sigma_rel", "pixel_dropout", "holes", "hole_size", "seed"))
elif disturbance:
    raise SystemExit(f"Unknown S4 disturbance type: {disturbance.get('type')}")
(output / "s4.env").write_text(f"CAPSTONE_S4_MOTION={motion}\nCAPSTONE_S4_DEPTH={depth}\n", encoding="utf-8")
print(world.name, f"/workspace/{map_yaml}")
PYTHON
)
  read -r world_name map <<< "$selection"
  export S1_WORLD_FILE="$out/world.wbt" S1_WORLD_NAME="$world_name"
  cat > "$out/world.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      SIM_WORLD: "${S1_WORLD_NAME:?}"
    volumes:
      - "${S1_WORLD_FILE:?}:/opt/capstone/simulation/worlds/${S1_WORLD_NAME:?}:ro"
YAML
  if [[ "$scenario" == S2 ]]; then
    export S2_EVIDENCE_DIR="$out"
    cat > "$out/s2.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      S2_CROSSING: "1"
    volumes:
      - "./simulation/controllers/s2_crossing:/opt/capstone/simulation/controllers/s2_crossing:ro"
      - "${S2_EVIDENCE_DIR:?}:/s2-evidence"
YAML
  fi
  if [[ "$scenario" == S3 ]]; then
    export S3_EVIDENCE_DIR="$out"
    cat > "$out/s3.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      S3_BLOCKAGE: "1"
    volumes:
      - "./simulation/controllers/s3_blockage:/opt/capstone/simulation/controllers/s3_blockage:ro"
      - "${S3_EVIDENCE_DIR:?}:/s3-evidence"
YAML
  fi
  if [[ "$scenario" == S4 ]]; then
    export S4_ENV_FILE="$out/s4.env"
    cat > "$out/s4.compose.yml" <<'YAML'
services:
  simulator:
    env_file:
      - "${S4_ENV_FILE:?}"
YAML
  fi
  if [[ "${S1_PHYSICAL_EVIDENCE:-0}" == 1 ]]; then
    export SCENARIO_EVIDENCE_DIR="$out"
    cat > "$out/evidence.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      CAPSTONE_PHYSICAL_CSV: /physical/physical.csv
    volumes:
      - "${SCENARIO_EVIDENCE_DIR:?}:/physical"
YAML
  fi
  if [[ "$overlay" == 1 ]]; then
    # compose.gui.yml already mounts ./simulation, so the controller is in the container.
    cat > "$out/overlay.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      CAPSTONE_OVERLAY: "1"
YAML
  fi
  if ! "$gui"; then
    compose+=(-f compose.yml)
  fi
  compose+=(-f "$out/world.compose.yml")
  if [[ "$overlay" == 1 ]]; then
    compose+=(-f "$out/overlay.compose.yml")
  fi
  if [[ "${S1_PHYSICAL_EVIDENCE:-0}" == 1 ]]; then
    compose+=(-f "$out/evidence.compose.yml")
  fi
  if [[ "$scenario" == S2 || "$scenario" == S3 || "$scenario" == S4 ]]; then
    compose+=(-f "$out/${scenario,,}.compose.yml")
  fi
  if [[ "$scenario" == S3 || "$scenario" == S4 ]]; then
    manifest=/episode/mission.json
  fi
fi
cleanup() {
  docker stop -t 8 "$autonomy" >/dev/null 2>&1 || true
  if "$gui" && [[ "$rviz" == 1 ]]; then
    docker logs "$viewer" > "$out/rviz.log" 2>&1 || true
    docker rm -f "$viewer" >/dev/null 2>&1 || true
  fi
  "${compose[@]}" logs --no-color simulator > "$out/simulator.log" || true
  "${compose[@]}" down --remove-orphans >/dev/null || true
}
trap cleanup EXIT
trap 'exit 130' INT
trap 'exit 143' TERM

printf '%s\n' "$profile" > "$out/profile.txt"
if [[ -n "$model" ]]; then
  sha256sum -- "$model" | cut -d ' ' -f 1 > "$out/g1-model.sha256"
fi
echo "Журналы: $out (сцена $scene, $episode, $profile)"
"${compose[@]}" up -d --no-build simulator
if "$gui" && [[ "$rviz" == 1 ]]; then
  "${compose[@]}" run --no-deps -d --name "$viewer" gui \
    bash /workspace/scripts/rviz_s1.sh "${scenario,,}"
fi
# Expand ROS launch variables inside the dev container.
# shellcheck disable=SC2016
"${compose[@]}" run --rm --no-deps --name "$autonomy" -v "$out:/episode" "${model_args[@]}" \
  -e "S1_PPO_RECOVERY=$recovery_arg" \
  -e "S1_PROFILE=$profile" -e "S1_MANIFEST=$manifest" -e "S1_MAP=$map" \
  -e "S1_PHYSICAL_EVIDENCE=${S1_PHYSICAL_EVIDENCE:-0}" dev bash -c '
  set -e
  source /workspace/ros2_ws/install/setup.bash
  timeout 90s ros2 topic echo --once /clock rosgraph_msgs/msg/Clock \
    --qos-reliability best_effort >/dev/null || {
    echo "Webots не начал публиковать /clock." >&2
    exit 1
  }
  performance_args=()
  if [[ "$S1_PHYSICAL_EVIDENCE" == 1 ]]; then
    performance_args=(localization_performance_output:=/episode/g1-performance.csv
                      control_performance_output:=/episode/g4-performance.csv)
    PYTHONUNBUFFERED=1 ros2 topic echo /diagnostics diagnostic_msgs/msg/DiagnosticArray       > /episode/diagnostics.yaml 2>/episode/diagnostics.stderr &
  fi
  model_arg=()
  if [[ -n ${S1_MODEL:-} ]]; then
    model_arg=("localization_model:=$S1_MODEL")
  fi
  exec ros2 launch /workspace/ros2_ws/src/capstone_bringup/launch/autonomy.launch.py \
    "profile:=$S1_PROFILE" "manifest:=$S1_MANIFEST" "map_yaml:=$S1_MAP" \
    "${model_arg[@]}" "${performance_args[@]}" \
    "ppo_recovery_enabled:=$S1_PPO_RECOVERY" event_log:=/episode/events.csv
' 2>&1 | tee "$out/autonomy.log"
