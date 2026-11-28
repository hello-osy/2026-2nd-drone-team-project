#!/usr/bin/env bash
# Sim PC (Jetson-in-the-loop): forward PX4 SITL onboard MAVLink (:14540) to/from the Jetson.
exec "$(dirname "$0")/../../common/scripts/run.sh" "$(dirname "$0")/.." relay "$@"
