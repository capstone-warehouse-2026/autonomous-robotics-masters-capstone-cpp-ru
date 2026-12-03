#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/.."

scene=${SCENE:-}
episode=${EPISODE:-}
if [[ -z "$scene" ]]; then
  scene=1
  if [[ "$episode" == s1-test_0-* ]]; then scene=2; fi
fi
case "$scene" in
  1) episode=${episode:-s1-dev} ;;
  2) episode=${episode:-s1-test_0-01} ;;
  *) echo "SCENE должен быть 1 (исходный склад) или 2 (отредактированный склад)." >&2; exit 2 ;;
esac
if [[ "$scene" == 1 && "$episode" != s1-dev ||
      "$scene" == 2 && ! "$episode" =~ ^s1-test_0-(0[1-9]|10)$ ]]; then
  echo "Эпизод $episode не относится к сцене $scene." >&2
  exit 2
fi

profile=${CONFIG:-C0}
case "$profile" in C0|C1|C2|C3|C4|C5|C6) ;; *) echo "Неизвестный профиль: $profile" >&2; exit 2;; esac
model=
if [[ "$profile" == C1 || "$profile" == C6 ]]; then
  if [[ -z "${G1_MODEL:-}" || ! -f "$G1_MODEL" || ! -r "$G1_MODEL" ]]; then
    echo "Для $profile укажите файл замороженной модели G1: G1_MODEL=/путь/к/модели." >&2
    exit 2
  fi
  model=$(realpath -- "$G1_MODEL")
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
out=$(mktemp -d "$PWD/results/${episode}.XXXXXX")
compose=(docker compose -p "$project")
gui=false
if [[ ${1:-} == --gui ]]; then
  shift
  gui=true
  compose+=("$@" --profile gui)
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
  layout="${episode#s1-}"
  layout="${layout%-*}"
  manifest="/workspace/ros2_ws/src/capstone_bringup/scenarios/s1/$episode.json"
  map="/workspace/ros2_ws/src/capstone_localization/maps/s1/$layout.yaml"
  python3 - "$manifest" "$layout" "$out" <<'PYTHON'
import hashlib
import json
import re
import sys
from pathlib import Path

manifest, layout, output = sys.argv[1:]
source = Path(manifest.removeprefix("/workspace/"))
output = Path(output)
catalog = json.loads((source.parent / "catalog.json").read_text(encoding="utf-8"))
entry = catalog[layout]
episode = json.loads(source.read_text(encoding="utf-8"))
world = Path(entry["world"])
map_yaml = Path(entry["map"])
map_data = map_yaml.with_suffix(".pgm")
expected = {
    source: next(row["sha256"] for row in entry["episodes"] if row["path"] == str(source)),
    world: entry["world_sha256"], map_yaml: entry["map_sha256"],
    map_data: entry["occupancy_sha256"],
}
for path, digest in expected.items():
    if hashlib.sha256(path.read_bytes()).hexdigest() != digest:
        raise SystemExit(f"S1 artifact SHA-256 mismatch: {path}")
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
(output / "world.wbt").write_text(text, encoding="utf-8")
(output / "manifest.json").write_bytes(source.read_bytes())
PYTHON
  export S1_WORLD_FILE="$out/world.wbt" S1_WORLD_NAME="s1_$layout.wbt"
  cat > "$out/world.compose.yml" <<'YAML'
services:
  simulator:
    environment:
      SIM_WORLD: "${S1_WORLD_NAME:?}"
    volumes:
      - "${S1_WORLD_FILE:?}:/opt/capstone/simulation/worlds/${S1_WORLD_NAME:?}:ro"
YAML
  if ! "$gui"; then
    compose+=(-f compose.yml)
  fi
  compose+=(-f "$out/world.compose.yml")
fi
cleanup() {
  docker stop -t 8 "$autonomy" >/dev/null 2>&1 || true
  if "$gui"; then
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
if "$gui"; then
  "${compose[@]}" run --no-deps -d --name "$viewer" gui \
    bash /workspace/scripts/rviz_s1.sh
fi
# Expand ROS launch variables inside the dev container.
# shellcheck disable=SC2016
"${compose[@]}" run --rm --no-deps --name "$autonomy" -v "$out:/episode" "${model_args[@]}" \
  -e "S1_PROFILE=$profile" -e "S1_MANIFEST=$manifest" -e "S1_MAP=$map" dev bash -c '
  set -e
  source /workspace/ros2_ws/install/setup.bash
  timeout 90s ros2 topic echo --once /clock rosgraph_msgs/msg/Clock \
    --qos-reliability best_effort >/dev/null || {
    echo "Webots не начал публиковать /clock." >&2
    exit 1
  }
  model_arg=()
  if [[ -n ${S1_MODEL:-} ]]; then
    model_arg=("localization_model:=$S1_MODEL")
  fi
  exec ros2 launch /workspace/ros2_ws/src/capstone_bringup/launch/autonomy.launch.py \
    "profile:=$S1_PROFILE" "manifest:=$S1_MANIFEST" "map_yaml:=$S1_MAP" \
    "${model_arg[@]}" \
    event_log:=/episode/events.csv
' 2>&1 | tee "$out/autonomy.log"
