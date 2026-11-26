#!/bin/bash
# Putar ulang rekaman rosbag sebuah misi di RViz.
# Pakai:  bash tools/putar_ulang_misi.sh <id_misi | folder_misi> [kecepatan, mis. 2.0]
# Contoh: bash tools/putar_ulang_misi.sh 20261126_101500_123456 2
# Domain ROS 42 dipakai supaya rekaman TIDAK tercampur dengan robot yang sedang hidup (domain 7).
set -e
ARG=${1:?id misi atau folder misi}
RATE=${2:-1.0}
RUNS=$HOME/mrm1_ws/hasil/soil_missions
DIR=$ARG; [ -d "$DIR" ] || DIR=$RUNS/$ARG
BAG=$DIR/rosbag
[ -d "$BAG" ] || { echo "Rekaman tidak ditemukan: $BAG"; ls -t $RUNS | head -5; exit 1; }
source /opt/ros/humble/setup.bash
source $HOME/mrm1_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file://$HOME/mrm1_ws/config/cyclonedds_laptop.xml ROS_DOMAIN_ID=42
ros2 bag info "$BAG" | grep -E "Duration|Bag size|Messages"
rviz2 -d $HOME/mrm1_ws/tools/putar_ulang_misi.rviz --ros-args -p use_sim_time:=true &
RVIZ=$!
sleep 3
trap 'kill -INT $RVIZ 2>/dev/null' EXIT
ros2 bag play "$BAG" --clock --rate "$RATE"
echo "Selesai. Tutup jendela RViz untuk keluar."
wait $RVIZ
