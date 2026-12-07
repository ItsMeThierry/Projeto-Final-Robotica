#!/bin/bash
set -e
source /opt/ros/humble/setup.bash
colcon build --packages-select robo-vasco
echo "Build ok. Agora rode: source install/setup.bash"