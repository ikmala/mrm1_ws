#!/bin/bash
# Jalankan perintah ROS 2 di Jetson (domain 0, FastDDS, tanpa venv AI):  tools/ros_run.sh ros2 run slam_toolbox ...
source /opt/ros/humble/setup.bash
source "$HOME/mrm1_ws/install/setup.bash"
export ROS_DOMAIN_ID=0 RMW_IMPLEMENTATION=rmw_fastrtps_cpp PYTHONNOUSERSITE=1
# Modul mrm1_arm (arm_ik_node, soil_target, arm_plant_mission) memaksa default laptop (domain 7 + CycloneDDS) bila variabel ini tidak ada.
export MRM1_ROS_DOMAIN_ID=0 MRM1_RMW_IMPLEMENTATION=rmw_fastrtps_cpp MRM1_DEPLOYMENT_ROLE=edge
exec "$@"
