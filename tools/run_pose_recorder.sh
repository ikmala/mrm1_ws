#!/bin/bash
# Perekam (pemindaian lidar, pose AMCL) NYATA untuk mengkalibrasi pose_refine.  Jalankan di LAPTOP saat misi nyata (Nav2/AMCL laptop berjalan, domain 7).
# Hanya MEMBACA topik; tidak menerbitkan perintah gerak.  Rekaman otomatis tiap robot berhenti >= 3 s dan sudah pindah >= 0,30 m.
#
#   tools/run_pose_recorder.sh                 # mulai merekam (Ctrl-C untuk berhenti)
# Di terminal lain (domain 7):
#   ros2 topic pub --once /scan_pose_recorder/label std_msgs/msg/String "{data: GHB-R2-01}"            # label untuk rekaman berikutnya
#   ros2 topic pub --once /scan_pose_recorder/truth std_msgs/msg/Float64MultiArray "{data: [x, y, yaw]}"  # hasil ukur meteran (opsional, jadi kebenaran dasar)
#   ros2 service call /scan_pose_recorder/capture std_srvs/srv/Trigger                                  # rekam sekarang
# Evaluasi sesudah misi:
#   python3 -m mrm1_mobile.pose_capture ~/mrm1_ws/hasil/pose_validation --map ~/mrm1_ws/maps/peta_Greenhouse.yaml --json /tmp/pose_eval.json
export ROS_DOMAIN_ID=7 RMW_IMPLEMENTATION=rmw_cyclonedds_cpp CYCLONEDDS_URI=file:///home/ais/mrm1_ws/config/cyclonedds_laptop.xml
source /opt/ros/humble/setup.bash && source /home/ais/mrm1_ws/install/setup.bash
exec ros2 run mrm1_mobile scan_pose_recorder --ros-args -p out_dir:=/home/ais/mrm1_ws/hasil/pose_validation "$@"
