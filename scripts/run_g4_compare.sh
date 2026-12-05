#!/usr/bin/env bash
# Reproducible G4 comparison: full PPO component matrix, then paired C0/C4
# system missions in Webots. Existing docs/g4_results artifacts are never overwritten.
set -euo pipefail
ROOT=$(cd "$(dirname "$0")/.." && pwd)
cd "$ROOT"

out=${1:?usage: run_g4_compare.sh OUTPUT_DIRECTORY [all|matrix|system] [series args]}
mode=${2:-all}
if (( $# >= 2 )); then shift 2; else shift; fi
case "$mode" in all|matrix|system) ;; *) echo "Unknown mode: $mode" >&2; exit 2 ;; esac
if [[ "$mode" != matrix ]]; then
  if [[ ! -f ros2_ws/install/setup.bash || ! -x ros2_ws/build/capstone_mission/mission_node ]]; then
    echo "Сначала make build" >&2; exit 2;
  fi
fi
if [[ "$mode" != system ]]; then

required=(
  data/g4/models/seed_0/best_model.zip
  data/g4/models/seed_1/best_model.zip
  data/g4/models/seed_2/best_model.zip
  data/g4/models/seed_0_no_dr/best_model.zip
)
missing=0
for checkpoint in "${required[@]}"; do
  if [[ ! -s "$checkpoint" ]]; then
    printf 'Не найден checkpoint: %s\n' "$checkpoint" >&2
    missing=1
  fi
done
if (( missing )); then
  cat >&2 <<'HELP'
Сначала подготовьте существующие checkpoint-файлы:
  make g4-train G4_SEEDS="0 1 2"
  make g4-train G4_SEEDS="0" TRAIN_ARGS=--no-randomization
Затем экспортируйте выбранный по validation checkpoint для Webots C4:
  make g4-model CHECKPOINT=data/g4/models/seed_2/best_model.zip
HELP
  exit 2
fi

# run_s1_series validates the manifest and resumes completed episodes in-place.
mkdir -p "$(dirname "$out")" data/g4/eval

# Existing resumable evaluation matrix: 3 training seeds plus the documented
# seed-0 no-domain-randomization ablation; 3 splits x 7 conditions x 2 shield modes.
docker compose --profile train build train-control
docker compose --profile train run --rm -T train-control bash -se <<'MATRIX'
set -euo pipefail
cd /workspace/ml/control
bash eval_matrix.sh
out=../../data/g4/eval
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
# Only the 42 expected matrix files, never legacy eval_*.csv.
for split in test ood hard; do
  for condition in nominal m08 m12 m06 delay4 odom05 dr; do
    for shield in noshield shield; do
      f="$out/${split}_${condition}_${shield}.csv"
      test -s "$f"
      ln -s "$(realpath "$f")" "$tmp/$(basename "$f")"
    done
  done
done
python3 analyze.py "$tmp" > "$out/summary.md.tmp"
mv "$out/summary.md.tmp" "$out/summary.md"
MATRIX
fi

if [[ "$mode" != matrix ]]; then
  make --no-print-directory dev-image
  docker compose build simulator
# New system-level paired series: same mission episodes in C0 (MPC) and C4 (PPO).
# This is distinct from the existing trajectory-following measurements in docs/g4_results/metrics.csv.
python3 scripts/run_s1_series.py \
  --families S1 S2 S3 S4 --profiles C0 C4 --headless --no-rviz --out "$out" "$@"
fi
