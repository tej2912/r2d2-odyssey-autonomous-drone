#!/bin/bash
# Fly scenarios one after another, retrying when Gazebo itself crashes.
#   bash batch.sh vo "jump --fault-after 20" ...
source /opt/ros/humble/setup.bash
cd "$(dirname "$0")"; export PYTHONDONTWRITEBYTECODE=1
for s in "$@"; do
  for try in 1 2 3; do
    timeout 400 python3 run_test.py $s --limit 300 > /tmp/last.txt 2>&1
    grep -q GAZEBO_CRASHED /tmp/last.txt || break
    echo "gazebo crashed, retrying $s"
  done
  D=$(ls -td /opt/airmouse-sim/runs/* | head -1); echo "######## $s $D"
  python3 - "$D/result.json" <<'P' || tail -5 /tmp/last.txt
import json,sys
r=json.load(open(sys.argv[1]))
for k in "real_time_factor ended_s flight_exit phases faults cells_scanned cells_in_maze notes ignored_detections return_reason min_wall_gap_beyond_rotors final_xyz still_airborne land_command_sent odometry_fault_s_after_arming modes dead gcs_error".split(): print(" ",k,r.get(k))
P
done
echo BATCH_DONE
