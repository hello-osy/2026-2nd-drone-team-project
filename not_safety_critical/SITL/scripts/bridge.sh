#!/usr/bin/env bash
# Terminal 2: Gazebo camera topics -> ROS 2 (reuses concept_design bridge).
export GZ_IP=127.0.0.1   # same gz-transport address as sim.sh
exec "$(dirname "$0")/../../concept_design/scripts/bridge.sh"
