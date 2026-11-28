#!/usr/bin/env bash
# Terminal 2: Gazebo camera topics -> ROS 2 (reuses concept_design bridge).
exec "$(dirname "$0")/../../concept_design/scripts/bridge.sh"
