#!/usr/bin/env bash
# docs/07 P0: inventory of the Studio container interfaces.
#
# Run after `sim/run_studio_sim.sh --check` (container up, renderer optional).
# Output is meant to be pasted into docs/00.
set -uo pipefail

CONTAINER="${HYWK_STUDIO_CONTAINER:-67qsi-k1}"
CAM_INFO_TOPIC="${HYWK_CAM_INFO_TOPIC:-/rgbd_camera/rgb/camera_info}"
CAM_TOPIC="${HYWK_CAM_TOPIC:-/rgbd_camera/rgb/image_compressed}"

docker exec "$CONTAINER" bash -lc "
  source /opt/ros/humble/setup.bash
  export PYTHONPATH=/opt/booster/python3/site-packages:\${PYTHONPATH}

  echo '== ros2 topic list'
  ros2 topic list | sort

  echo
  echo '== camera info (once)'
  timeout 6 ros2 topic echo --once '$CAM_INFO_TOPIC' 2>&1 | head -20

  echo
  echo '== camera image rate (3 s)'
  timeout 3 ros2 topic hz '$CAM_TOPIC' 2>&1 | tail -3

  echo
  echo '== depth topics'
  ros2 topic list | grep -i depth || echo 'no depth topic'

  echo
  echo '== low_state motor counts'
  timeout 6 ros2 topic echo --once /rt/low_state 2>&1 | python3 -c '
import sys, re
text = sys.stdin.read()
m = re.search(r\"motor_state_serial:\s*\[(.*?)\]\", text, re.S)
print(\"low_state bytes:\", len(text))
print(\"motor_state_serial entries:\", text.count(\"- q:\") if m else \"not found\")
'

  echo
  echo '== odometer_state'
  timeout 5 ros2 topic echo --once /rt/odometer_state 2>&1 | head -8

  echo
  echo '== fall_down'
  timeout 5 ros2 topic echo --once /rt/fall_down 2>&1 | head -8
" 2>&1 | sed 's/\x1b\[[0-9;]*m//g'
