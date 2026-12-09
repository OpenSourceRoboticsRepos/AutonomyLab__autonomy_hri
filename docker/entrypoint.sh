#!/bin/bash
# Source the workspace and put the ROS 1 master on 11300 + ROS_DOMAIN_ID.
source /catkin_ws/devel/setup.bash
export ROS_MASTER_URI=http://localhost:$((11300 + ${ROS_DOMAIN_ID:-423}))
export ROS_HOSTNAME=localhost
exec "$@"
