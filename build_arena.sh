rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to warehouse_task_challenge
source install/setup.bash