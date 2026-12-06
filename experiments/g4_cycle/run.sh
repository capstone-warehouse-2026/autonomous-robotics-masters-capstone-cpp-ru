#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out="results/g4-cycle-$(date +%Y%m%d-%H%M%S)"
mkdir "$out" -p
test ! -e "$out/series.json" || exit 1
make build PKG=capstone_control
status=0
make g4-compare G4_COMPARE_MODE=system G4_COMPARE_ARGS='--episodes s1-original-02' G4_COMPARE_OUT="$out" || status=$?
test -s "$out/series.json"
python3 experiments/g4_cycle/summarize.py "$out"
tar -czf "$out.tar.gz" -C results "${out#results/}"
echo "Mission runner exit: $status. Archive: $out.tar.gz"
