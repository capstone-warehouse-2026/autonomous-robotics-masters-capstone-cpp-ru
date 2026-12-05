#!/usr/bin/env bash
# Инструмент разработчика для фиксированной версии; алгоритм и настройки не меняются.
set -euo pipefail
if (( $# == 0 )); then
  echo 'Usage: G1_LOOP_EVENT_CSV=/output/loops.csv slam_with_loop_events.sh COMMAND [ARGS...]' >&2
  exit 2
fi
source_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$source_dir/../../.." && pwd)
expected=2dc90eac74ae212874958ba45caa94b843066a67247ca05d5206dec9a7785fc8
actual=$(sha256sum /opt/ros/jazzy/lib/libkartoSlamToolbox.so)
if [[ ${actual%% *} != "$expected" ]]; then
  echo 'Unsupported Karto library: rebuild and inspect TryCloseLoop/PLT before using this event hook.' >&2
  exit 3
fi
: "${G1_LOOP_EVENT_CSV:?Set a fresh CSV path for this run}"
if [[ -e "$G1_LOOP_EVENT_CSV" ]]; then
  echo 'Use a new loop-event CSV for each SLAM process.' >&2
  exit 4
fi
hook=${G1_LOOP_HOOK_SO:-"$repo_root/.cache/g1-mapping-tools/build/libg1_loop_event_hook.so"}
test -r "$hook"
# Загружаем только в процесс SLAM. Вызов исходного экспортируемого метода всегда сохраняется.
export LD_PRELOAD="$hook${LD_PRELOAD:+:$LD_PRELOAD}"
exec "$@"
