#!/usr/bin/env bash
# Регрессия потребителя: настоящее чтение Nav2, политика неизвестных клеток и связность станций.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
set -u
source_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
repo_root=$(cd "$source_dir/../../.." && pwd)
cd "$repo_root"
build_dir=${G1_MAPPING_TOOLS_BUILD:-"$repo_root/.cache/g1-mapping-tools/build"}
output=${1:-"$repo_root/.cache/g1-saved-map-check"}
mkdir -p "$output"
"$build_dir/map_nav_check" ros2_ws/src/capstone_localization/maps/warehouse-map.yaml \
  "$output/nav2-counts.json" "$output/nav2-grid.int8"
python3 "$source_dir/audit_map.py" \
  --map ros2_ws/src/capstone_localization/maps/warehouse-map.yaml \
  --world simulation/worlds/warehouse.wbt --mapio-grid "$output/nav2-grid.int8" \
  --output "$output/consumer-audit.json"
python3 - "$output/consumer-audit.json" <<'PY'
from pathlib import Path
import json
import sys
report = json.loads(Path(sys.argv[1]).read_text())
assert report['mapio_binary_checked']
assert report['counts']['unknown'] > 0, 'Unknown map cells disappeared'
assert len(report['stations']) == 6
assert all(s['cell_value'] == 0 and s['reachable_unknown_blocked'] for s in report['stations']), 'Station disconnected when unknown is blocked'
print('PASS saved warehouse map: Nav2 encoding, unknown blocked, six reachable stations')
PY
sha256sum -c ros2_ws/src/capstone_localization/maps/SHA256SUMS
