#!/bin/bash
# Headless demo: ROS master on 11300+ROS_DOMAIN_ID, the authors' four grid nodes
# (docker/demo.launch) and the synthetic detection driver (docker/scenario.py).
# Env knobs: EXP_A_TRIALS (24) EXP_B_REPEATS (3) EXP_B_DISTANCES ROBUST_TRIALS (6)
#            TRIAL_SECONDS (10) GAP_SECONDS (6) SEED (2017)
source /catkin_ws/devel/setup.bash
PORT=$((11300 + ${ROS_DOMAIN_ID:-423}))
export ROS_MASTER_URI=http://localhost:${PORT}
export ROS_HOSTNAME=localhost
export ROS_LOG_DIR=${ROS_LOG_DIR:-/tmp/roslog}
D=$(dirname "$(readlink -f "$0")")

roscore -p ${PORT} >/tmp/roscore.log 2>&1 &
CORE=$!
for i in $(seq 1 30); do rostopic list >/dev/null 2>&1 && break; sleep 0.5; done
roslaunch --wait ${D}/demo.launch >/tmp/fusion.log 2>&1 &
LAUNCH=$!
sleep 4
echo "[demo] nodes: $(rosnode list | tr '\n' ' ')"
python ${D}/scenario.py
RC=$?
echo "[demo] nodes still alive at the end: $(rosnode list | tr '\n' ' ')"
kill -INT ${LAUNCH} 2>/dev/null; wait ${LAUNCH} 2>/dev/null
kill -INT ${CORE} 2>/dev/null; wait ${CORE} 2>/dev/null
echo "[demo] grid node ERROR lines in log: $(grep -c -E "ERROR|FATAL" /tmp/fusion.log)"; grep -E "ERROR|FATAL" /tmp/fusion.log | sort | uniq -c | sort -rn | head -3; grep -B2 -A3 FATAL /tmp/fusion.log | head -20
if grep -q FATAL /tmp/fusion.log; then echo "[demo] a grid node aborted -> overall FAIL"; RC=1; fi
exit ${RC}
