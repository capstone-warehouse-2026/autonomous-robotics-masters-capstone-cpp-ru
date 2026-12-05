#!/usr/bin/env bash
set -eo pipefail
root=$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)
# shellcheck source=/dev/null
source /opt/ros/jazzy/setup.bash
# shellcheck source=/dev/null
source "${G5_INSTALL_DIR:-$root/ros2_ws/install}/setup.bash"
exec /usr/bin/python3 "$root/scripts/run_fleet_system.py" "$@"
