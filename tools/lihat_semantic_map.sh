#!/usr/bin/env bash
# Tampilkan semantic plant map 3-D (point cloud daun + peta 2D greenhouse) di RViz.
#   bash ~/mrm1_ws/tools/lihat_semantic_map.sh [folder_misi] [peta.yaml]
# Tutup jendela RViz untuk berhenti (publisher ikut dimatikan).
MISSION=${1:-$HOME/mrm1_ws/captures/gh_20261020}
MAP=${2:-$HOME/mrm1_ws/maps/peta_Greenhouse.yaml}
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
source /opt/ros/humble/setup.bash
source "$HOME/mrm1_ws/install/setup.bash"
ros2 run mrm1_semantic_mapping ply_pointcloud_publisher --ros-args \
  -p ply_path:="$MISSION/semantic_map/semantic_map.ply" -p map_yaml:="$MAP" &
PUB=$!
trap 'kill $PUB 2>/dev/null' EXIT
rviz2 -d "$HOME/mrm1_ws/config/semantic_plant_map.rviz"
