#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$0")/../.."
out=${1:-results/g4-paired-$(date +%Y%m%d-%H%M%S)}
pairs=${2:-20}
[[ $pairs =~ ^([1-9]|1[0-9]|20)$ ]] || { echo 'pairs per case: 1..20' >&2; exit 2; }
mkdir -p "$(dirname "$out")"
mkdir "$out" # fresh directory; never overwrite a series
out=$(realpath "$out")
tmp=$(mktemp -d)
trap 'rm -rf -- "$tmp"' EXIT
ort="$tmp/ort"
mkdir "$ort"
archive=docker/vendor/onnxruntime-linux-x64-1.31.0.tar.gz
model=ros2_ws/src/capstone_control/models/ppo_policy.onnx
tar -xzf "$archive" -C "$ort" --strip-components=1
c=ros2_ws/src/capstone_control
s=ros2_ws/src/capstone_safety
g++ -std=c++17 -O2 -Wall -Wextra -I"$c/include" -I"$s/include" -isystem "$ort/include" \
  experiments/g4_paired/bench.cpp "$c"/src/{mpc_controller,ppo_controller,ppo_observation,path_tracker,checkers,command_limiter}.cpp \
  "$s/src/safety_core.cpp" -L"$ort/lib" -Wl,-rpath,"$ort/lib" -lonnxruntime -o "$tmp/bench"
{
  git rev-parse HEAD
  g++ --version | head -1
  sha256sum "$model" "$archive" experiments/g4_paired/{bench.cpp,run.sh}
  echo "pairs_per_case=$pairs"
} > "$out/manifest.txt"
"$tmp/bench" "$model" "$pairs" "$out/episodes.csv"
echo "$out/episodes.csv"
