#!/usr/bin/env bash
# Запускаем только в изолированном Docker-контейнере, например с --network none; Webots не нужен.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
if (( $# != 2 )); then
  echo 'Usage: run.sh INPUT_PREFIX OUTPUT_DIRECTORY' >&2
  exit 2
fi
source_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$source_dir/../../../.." && pwd)
prefix=$1
output=$2
test -r "$prefix.posegraph"
test -r "$prefix.data"
mkdir -p "$output"
build_dir="$repo_root/.cache/g1-selected-scan-replay/build"
cmake -S "$source_dir" -B "$build_dir" -DCMAKE_BUILD_TYPE=Release
cmake --build "$build_dir" -j2
for mode in baseline candidate; do
  "$build_dir/replay" "$prefix.posegraph" "$prefix.data" "$mode" "$output/$mode" > "$output/$mode.log" 2>&1
done
