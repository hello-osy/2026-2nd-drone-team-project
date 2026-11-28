#!/usr/bin/env bash
# Sim PC (Jetson-in-the-loop): serve Gazebo cameras as MJPEG on :8090 for the Jetson tracker.
exec "$(dirname "$0")/../../common/scripts/run.sh" "$(dirname "$0")/.." camserver "$@"
