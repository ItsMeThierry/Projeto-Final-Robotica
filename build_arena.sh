#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to warehouse_task_challenge
echo "Build ok. Agora rode: source install/setup.bash"