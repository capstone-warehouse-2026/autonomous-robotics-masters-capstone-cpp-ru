#!/usr/bin/env bash
set -eo pipefail
# Installed at this path in the GUI image.
# shellcheck source=/dev/null
source /etc/capstone_dev.sh
exec rviz2 -d "/workspace/rviz/${1:-s1}.rviz" --ros-args -p use_sim_time:=true
