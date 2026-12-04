#!/usr/bin/env bash
# G3 defense demonstration: runs TWO full Webots + ROS 2 simulations on the exact same episode
# with different global planners:
#   1) CONFIG=C0 — Method A (classical A* with fixed clearance + observed occupancy cost)
#   2) CONFIG=C3 — Method B (CNN learned delay cost + same A* and hard collision mask)
#
# Automatically monitors events.csv for a terminal event (episode_completed / failed / fault /
# cancelled) and stops each simulation cleanly before starting the next one.
#
# Usage:
#   bash scripts/run_g3_demo.sh                 # headless S2 (s2-test_0-dev), C0 then C3
#   bash scripts/run_g3_demo.sh --gui           # Webots + RViz windows for both runs
#   SCENARIO=S1 EPISODE=s1-original-01 bash scripts/run_g3_demo.sh --gui
#   bash scripts/run_g3_demo.sh --check         # validate scripts and arguments without Docker
set -euo pipefail
cd "$(dirname "$0")/.."

mode="headless"
check_only=0
while [[ $# -gt 0 ]]; do
  case "$1" in
    --gui) mode="gui"; shift ;;
    --headless) mode="headless"; shift ;;
    --check) check_only=1; shift ;;
    -h|--help)
      sed -n '2,14p' "$0" | sed 's/^# \{0,1\}//'
      exit 0
      ;;
    *) echo "Неизвестный аргумент: $1" >&2; exit 2 ;;
  esac
done

scenario="${SCENARIO:-S2}"
scene="${SCENE:-}"
episode="${EPISODE:-}"
wall_timeout="${G3_WALL_TIMEOUT:-600}"
if [[ -z "$episode" ]]; then
  if [[ "$scenario" == S2 ]]; then
    scene="${scene:-2}"
    episode="$([[ "$scene" == 1 ]] && echo "s2-original-01" || echo "s2-test_0-dev")"
  else
    scene="${scene:-1}"
    episode="$([[ "$scene" == 1 ]] && echo "s1-original-01" || echo "s1-test_0-01")"
  fi
fi

if [[ "$check_only" -eq 1 ]]; then
  SCENARIO="$scenario" SCENE="$scene" EPISODE="$episode" CONFIG=C0 bash scripts/run_s1.sh --check
  SCENARIO="$scenario" SCENE="$scene" EPISODE="$episode" CONFIG=C3 bash scripts/run_s1.sh --check
  python3 scripts/compare_g3_runs.py --help >/dev/null
  echo "OK: run_g3_demo.sh checks passed (scenario=$scenario episode=$episode mode=$mode)"
  exit 0
fi

stamp="$(date +%Y%m%d-%H%M%S)"
out_root="${G3_DEMO_DIR:-$PWD/results/g3-demo-${scenario,,}-${episode}-${stamp}}"
mkdir -p "$out_root"

run_one() {
  local cfg="$1"
  local label="$2"
  local run_dir="$out_root/${cfg}-${label}"
  echo ""
  echo "========================================================================"
  echo "G3 DEMO: запуск симуляции ${cfg} (${label}) — ${scenario} / ${episode} [${mode}]"
  echo "Журналы: ${run_dir}"
  echo "========================================================================"
  python3 - "$scenario" "$scene" "$episode" "$cfg" "$mode" "$run_dir" "$wall_timeout" <<'PY'
import csv
import os
import signal
import subprocess
import sys
import time
from pathlib import Path

scenario, scene, episode, cfg, mode, run_dir_s, timeout_s = sys.argv[1:]
run_dir = Path(run_dir_s)
deadline = time.monotonic() + float(timeout_s)
TERMINAL = {"episode_completed", "episode_failed", "episode_fault", "episode_cancelled"}

env = dict(
    os.environ,
    SCENARIO=scenario,
    SCENE=scene,
    EPISODE=episode,
    CONFIG=cfg,
    S1_PHYSICAL_EVIDENCE="1",
    S1_RUN_DIR=str(run_dir),
)
cmd = ["bash", "scripts/gui.sh", "scenario-s1"] if mode == "gui" else ["bash", "scripts/run_s1.sh"]
proc = subprocess.Popen(cmd, env=env, start_new_session=True)

def has_terminal(events_path: Path) -> str | None:
    if not events_path.is_file():
        return None
    try:
        with events_path.open(newline="", encoding="utf-8") as f:
            for row in reversed(list(csv.DictReader(f))):
                ev = (row.get("event") or "").strip()
                if ev in TERMINAL:
                    return ev
    except OSError:
        return None
    return None

def stop_proc():
    if proc.poll() is None:
        try:
            os.killpg(proc.pid, signal.SIGINT)
            proc.wait(timeout=35)
        except subprocess.TimeoutExpired:
            try:
                os.killpg(proc.pid, signal.SIGTERM)
                proc.wait(timeout=20)
            except subprocess.TimeoutExpired:
                os.killpg(proc.pid, signal.SIGKILL)
                proc.wait(timeout=10)

events_csv = run_dir / "events.csv"
try:
    while proc.poll() is None and time.monotonic() < deadline:
        term = has_terminal(events_csv)
        if term is not None:
            print(f"[G3 DEMO] {cfg} завершил миссию ({term}), останавливаем контейнеры...", flush=True)
            time.sleep(2.0)
            break
        time.sleep(1.0)
    else:
        if proc.poll() is None:
            print(f"[G3 DEMO] {cfg} достиг wall-clock лимита {timeout_s} с, останавливаем...", flush=True)
finally:
    stop_proc()
PY
}

run_one C0 classical
run_one C3 learned

echo ""
echo "========================================================================"
echo "Сводное сравнение двух симуляций G3 (C0 classical vs C3 learned)"
echo "========================================================================"
python3 scripts/compare_g3_runs.py \
  --classical "$out_root/C0-classical" \
  --learned "$out_root/C3-learned" \
  --out-md "$out_root/comparison.md" \
  --out-csv "$out_root/comparison.csv"
echo ""
echo "Сводка сохранена в: $out_root/comparison.md и $out_root/comparison.csv"
