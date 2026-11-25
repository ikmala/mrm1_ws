#!/bin/bash
# Jalankan seluruh tes: backend dan frontend di laptop, tes lengan/misi (butuh ROS) di Jetson.  Pakai: bash tools/run_all_tests.sh
set -u
echo "== backend (laptop)"; (cd "$HOME/MRM1/backend" && python3 -m pytest -q -p no:anyio 2>&1 | tail -1)
echo "== frontend (laptop)"; (cd "$HOME/MRM1/frontend" && npm test 2>&1 | grep -E "^# (pass|fail)" | tr '\n' ' '; echo)
echo "== arm/misi (Jetson)"
ssh -o BatchMode=yes -o ConnectTimeout=15 mrm1@100.124.25.87 'export PYTHONNOUSERSITE=1 ROS_DOMAIN_ID=77 ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp; source /opt/ros/humble/setup.bash; source ~/mrm1_dash/install/setup.bash; cd ~/mrm1_dash/src/mrm1_arm && python3 -m pytest -q -p no:cacheprovider test/test_clean_run.py test/test_loc_guard.py test/test_integrated_mission.py test/test_unified_mission.py test/test_arm_plant_mission_edge_param.py 2>&1 | tail -1' || echo "Jetson tidak terjangkau"
