#!/bin/bash
# Headless demo of autonomy_hri (replication helper). Usage: run_demo.sh [all|fusion|face]
# Prints per-part lines and "[demo] RESULT: PASS|FAIL".

WHAT=${1:-all}
source /catkin_ws/devel/setup.bash
set -u
export ROS_PACKAGE_PATH=/demo:$ROS_PACKAGE_PATH
export ROS_HOME=/tmp/ros_home
# private master per container; ROS_DOMAIN_ID is a ROS 2 concept, use it only to pick a unique port
export ROS_MASTER_URI=http://localhost:$((11311 + ${ROS_DOMAIN_ID:-0}))
OK=1
run_part() {  # $1 = launch file, $2 = tag
  local log=/tmp/$2.log
  echo "[demo] ===== $2 ====="
  timeout 120 roslaunch -p $((11311 + ${ROS_DOMAIN_ID:-0})) /demo/$1 > "$log" 2>&1
  grep -E '^\[demo\]|\[scene\]|\[face\]' "$log" | sed 's/^.*\(\[scene\]\|\[face\]\)/[demo] \1/'
  if ! grep -q "^\[demo\] ${2^^}: PASS" "$log"; then
    OK=0
    echo "[demo] --- tail of $2 log ---"; tail -n 30 "$log"
  fi
}
case "$WHAT" in
  all)    run_part fusion_demo.launch fusion; run_part face_demo.launch face ;;
  fusion) run_part fusion_demo.launch fusion ;;
  face)   run_part face_demo.launch face ;;
  *) echo "usage: $0 [all|fusion|face]"; exit 2 ;;
esac
if [ $OK = 1 ]; then echo "[demo] RESULT: PASS"; exit 0; else echo "[demo] RESULT: FAIL"; exit 1; fi
