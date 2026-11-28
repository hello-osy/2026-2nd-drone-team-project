#!/usr/bin/env bash
# Start (default) or reset the simulated ball:  ball.sh [start|stop]
set -eo pipefail
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}
VALUE=true; [[ ${1:-start} == stop ]] && VALUE=false
exec ros2 topic pub -r 2 /pd/ball/run std_msgs/msg/Bool "{data: $VALUE}"
