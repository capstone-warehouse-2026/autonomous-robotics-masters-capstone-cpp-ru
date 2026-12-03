#!/usr/bin/env bash
set -eo pipefail
exec 2>&1
source /opt/ros/jazzy/setup.bash
export MAKEFLAGS=-j2 CMAKE_BUILD_PARALLEL_LEVEL=2 PYTHONDONTWRITEBYTECODE=1
mkdir -p /validation/clean-build
cd /validation/clean-build
colcon build --base-paths /source/ros2_ws/src --packages-up-to capstone_localization capstone_benchmark --executor sequential --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON
source install/setup.bash
colcon test --base-paths /source/ros2_ws/src --packages-select capstone_localization capstone_benchmark --return-code-on-test-failure --event-handlers console_direct+ --ctest-args --output-on-failure
colcon test-result --verbose
export G1_REPLAY=/validation/clean-build/install/capstone_localization/lib/capstone_localization/localization_replay
python3 -m unittest discover -s /source/ml/localization -v
python3 -m unittest discover -s /source/integration/g1_v1 -v
python3 -m unittest discover -s /source/integration/g1_v1/webots-demo -v
python3 -m unittest discover -s /source/integration/g1_v1/mapping -v
export G1_INSTALL_PREFIX=/validation/clean-build/install G1_ROS_DISTRO=jazzy
bash /source/integration/g1_v1/smoke.sh mock
bash /source/integration/g1_v1/smoke.sh real
bash /source/integration/g1_v1/replay_smoke.sh
echo 'PASS G1 clean source export: packages, ML, integration, demo, mapping and mock/real/replay'
