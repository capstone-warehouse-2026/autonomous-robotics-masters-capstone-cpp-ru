#!/usr/bin/env bash
set -eo pipefail
source /etc/capstone_dev.sh
exec rviz2 -d /workspace/rviz/s1.rviz --ros-args -p use_sim_time:=true
