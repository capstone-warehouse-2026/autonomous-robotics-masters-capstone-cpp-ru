#!/usr/bin/env bash
set -euo pipefail
root=${G5_ROOT:-$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)}
bin=${G5_BIN:-/opt/g5-build}
out=${1:?usage: run.sh OUTPUT_DIRECTORY}
mkdir -p "$out"
if [[ -n $(find "$out" -mindepth 1 -maxdepth 1 -print -quit) ]]; then
  echo 'Output directory must be empty; prior results are never overwritten.' >&2
  exit 2
fi
python3 "$root/integration/g5_acceptance/suite.py" --root "$root" validate
models="$root/ros2_ws/src/capstone_mission/models"
args=()
for seed in 0 1 2; do
  args+=(--model "seed$seed=$models/dqn_seed_$seed.json")
  args+=(--ablation "ablation$seed=$models/dqn_no_congestion_seed_$seed.json")
done
python3 "$root/integration/g5_acceptance/suite.py" --root "$root" record "$out"
trap 'status=$?; printf "%s\n" "$status" > "$out/exit-code.txt"' EXIT
LC_ALL=C /usr/bin/time -v -o "$out/benchmark-resources.txt" \
  "$bin/dispatch_benchmark" --scenarios "$root/ml/mission/scenarios/test" \
  --output "$out" --commit "${G5_CODE_COMMIT:-unrecorded}" "${args[@]}" \
  > "$out/benchmark.log" 2>&1
LC_ALL=C /usr/bin/time -v -o "$out/aggregate-resources.txt" \
  "$bin/aggregate_dispatch" "$out/metrics.csv" "$out/summary.csv" \
  > "$out/aggregate.log" 2>&1
python3 "$root/integration/g5_acceptance/suite.py" --root "$root" verify "$out"
echo "PASS: 700 component episodes, five families, EDD + three DQN + three ablations. $out"
