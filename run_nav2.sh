source /opt/ros/humble/setup.bash
source install/setup.bash
ros2 launch nav2_bringup bringup_launch.py \
  use_sim_time:=True \
  map:=maps/warehouse_map.yaml \
  params_file:=/opt/ros/humble/share/nav2_bringup/params/nav2_params.yaml